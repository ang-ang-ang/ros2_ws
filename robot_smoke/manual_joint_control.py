#!/usr/bin/env python3
"""Interactive iNex joint/gripper control. Run on robot; use manual_control.sh locally.

Startup only reads. `on` explicitly powers the selected partition. Exit stops and
powers off this session's partition. `--check` / `--read-only` never mutate ROS.
"""
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import re
import select
import shlex
import signal
import subprocess
import sys
import tempfile
import threading
import time

try:
    from .joint_control_core import PARTS, finite_number, joint_names, plan_joint, validate_opening, validate_speed, wait_for_endpoint
except ImportError:  # Direct CLI/watchdog execution on the robot.
    from joint_control_core import PARTS, finite_number, joint_names, plan_joint, validate_opening, validate_speed, wait_for_endpoint


HELP = """
l / r / h / b    选择左臂 / 右臂 / 头部 / 腰部躯干
gl / gr          选择左夹爪 / 右夹爪
j 7              选择第 7 轴（编号从 1 开始）
show / status    当前分区关节角和限位 / 所有分区状态
on / off         选中关节分区上电 / 本会话分区下电
+1 / -0.5        当前关节相对增加 1° / 减少 0.5°
=20 / =-20       当前关节绝对角度（仍受单次变化上限约束）
speed 0.02       关节速度比例，0 < 比例 <= 0.05
init             初始化所选夹爪，可能引起夹爪动作
open 80          夹爪开口 80%，0 闭合，100 张开
force 20 10      夹爪力 20%、速度 10%
stop             软件停止关节运动（厂家接口不保证停止夹爪）
q / quit         停止关节、下电本会话分区并退出
Ctrl+C           中断当前动作并停止/下电；菜单空闲时退出
help             显示本帮助
"""


class MotionTokenError(RuntimeError):
    """The SDK has no active single-point token; distinct from transport faults."""


class Robot:
    def __init__(self, readonly=False):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from diagnostic_msgs.msg import DiagnosticArray
        from inex_ros2_interface.msg import RobotSystemStatus
        self.ros = rclpy
        self.readonly = readonly
        self.node = rclpy.create_node('inex_manual_joint_control_' + str(os.getpid()))
        self.lock = threading.Lock()
        self.latest = {}
        self.clients = {}
        self.publishers = {}
        self.owned = None
        self.original_mode = None
        self.grippers_initialized = set()
        self.gripper_configured = set()
        self.watch = None
        self.watch_thread = None
        self.watch_stop = threading.Event()
        self.session_dir = None
        self.goal_handle = None
        self.motion_keepalive = False
        self.last_motion_heartbeat = 0.0
        self.motion_heartbeat_confirmed = False
        self.motion_token_missing = False
        self.motion_token_deadline = 0.
        self.subs = []
        topics = [('/inex/system_status', RobotSystemStatus), ('/inex/joint_states', JointState),
                  ('/diagnostics', DiagnosticArray),
                  ('/motion_ctl/gripper/left/state', JointState), ('/motion_ctl/gripper/right/state', JointState)]
        for topic, cls in topics:
            def callback(msg, topic=topic):
                if topic == '/diagnostics' and not any(s.name == 'inex_controller' for s in msg.status):
                    return
                with self.lock:
                    self.latest[topic] = (time.monotonic(), msg)
            self.subs.append(self.node.create_subscription(cls, topic, callback, qos_profile_sensor_data))
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.spin_thread.start()
        model_file = Path('/opt/inex/config/robot/robot_model.yaml')
        import yaml
        self.model = yaml.safe_load(model_file.read_text())['robot_model']['groups']
        self.names = {}
        self.dof = {}
        self.wait_data()
        names = self.get('/inex/joint_states').name
        for key, part in PARTS.items():
            limits = self.call('get_motion_limits', 'GetMotionLimits', part=part.part)
            group = self.model[part.model_key]
            if limits.n != group['dof'] or not 0 < limits.n <= part.capacity:
                raise ValueError(f'{part.label} 机型轴数与控制器不一致。')
            self.dof[key] = limits.n
            self.names[key] = joint_names(names, group['joints'], part.prefix, limits.n)

    def get(self, topic, max_age=0.8):
        with self.lock:
            pair = self.latest.get(topic)
        if pair is None or time.monotonic() - pair[0] > max_age:
            raise RuntimeError('没有新鲜反馈：' + topic)
        return pair[1]

    def wait_data(self):
        deadline = time.monotonic() + 6
        while True:
            try:
                for topic in ('/inex/system_status', '/inex/joint_states', '/diagnostics'):
                    self.get(topic)
                return
            except RuntimeError:
                if time.monotonic() > deadline:
                    raise
                time.sleep(0.05)

    def wait_future(self, future, seconds=5, guard=None):
        deadline = time.monotonic() + seconds
        while not future.done():
            if guard:
                guard()
            if time.monotonic() > deadline:
                raise TimeoutError('ROS 响应超时；请检查驱动日志。')
            time.sleep(0.01)
        if guard:
            guard()
        return future.result()

    def call(self, name, typ, timeout=5, accepted_codes=(0,), **kwargs):
        from rosidl_runtime_py.utilities import get_service
        if self.readonly and name not in ('get_motion_limits', 'get_soft_limits', 'power_state', 'robot_mode', 'operation_state', 'calc_fk', 'calc_ik'):
            raise RuntimeError('只读模式禁止调用：' + name)
        if name not in self.clients:
            cls = get_service('inex_ros2_interface/srv/' + typ)
            self.clients[name] = (cls, self.node.create_client(cls, '/inex/' + name))
        cls, client = self.clients[name]
        if not client.wait_for_service(timeout_sec=1):
            raise RuntimeError('服务不可用：/inex/' + name)
        request = cls.Request()
        for key, value in kwargs.items():
            setattr(request, key, value)
        response = self.wait_future(client.call_async(request), timeout)
        if response.code not in accepted_codes:
            raise RuntimeError(f'/inex/{name} 返回错误 code={response.code}')
        return response

    def angles(self, key):
        msg = self.get('/inex/joint_states')
        values = dict(zip(msg.name, msg.position))
        return [math.degrees(finite_number(values[name])) for name in self.names[key]]

    def limits(self, key):
        response = self.call('get_soft_limits', 'GetSoftLimits', part=PARTS[key].part)
        n = self.dof[key]
        return list(response.q_min_deg[:n]), list(response.q_max_deg[:n])

    def healthy(self):
        status = self.get('/inex/system_status')
        self.get('/inex/joint_states')
        diagnostic = self.get('/diagnostics')
        controller = next(s for s in diagnostic.status if s.name == 'inex_controller')
        match = re.search(r'\bfault_part_mask=(\d+)\b', controller.message)
        if match is None or int(match[1]) != 0 or status.state == 3 or status.session_phase == 2:
            raise RuntimeError('控制器故障或诊断不可判定：' + controller.message)
        return status

    def snapshot(self):
        status = self.healthy()
        result = {'state': status.state, 'powered_mask': status.powered_mask, 'robot_mode': status.robot_mode,
                  'profile': status.profile, 'read_only': self.readonly, 'parts': {}}
        for key, part in PARTS.items():
            q = self.angles(key)
            lo, hi = self.limits(key)
            result['parts'][key] = {'label': part.label, 'dof': self.dof[key], 'names': self.names[key],
                                    'degrees': q, 'lower_deg': lo, 'upper_deg': hi,
                                    'out_of_limits': [i+1 for i, (v, a, b) in enumerate(zip(q, lo, hi)) if not a <= v <= b]}
        return result

    def write_session(self, part):
        path = self.session_dir / 'session.json'
        temp = path.with_suffix('.tmp')
        temp.write_text(json.dumps({'group': part.group if part else None, 'mask': part.mask if part else 0}))
        temp.replace(path)

    def start_watchdog(self):
        if self.watch is not None:
            if self.watch.poll() is not None:
                raise RuntimeError('看门狗已退出，请重启控制脚本。')
            return
        self.session_dir = Path(tempfile.mkdtemp(prefix='inex_manual_'))
        self.write_session(None)
        read_fd, write_fd = os.pipe()
        self.watch_fd = write_fd
        log = open(self.session_dir / 'watchdog.log', 'w')
        self.watch = subprocess.Popen([sys.executable, str(Path(__file__).resolve()), '--watchdog',
                                       str(read_fd), '--session-dir', str(self.session_dir)],
                                      pass_fds=(read_fd,), stdin=subprocess.DEVNULL, stdout=log,
                                      stderr=subprocess.STDOUT, start_new_session=True)
        log.close()
        os.close(read_fd)
        def heartbeat():
            while not self.watch_stop.is_set():
                try:
                    self.healthy()
                    os.write(write_fd, b'.')
                except RuntimeError:
                    pass  # stale ROS feedback stops the independent watchdog heartbeat
                except OSError:
                    break
                self.watch_stop.wait(0.2)
        self.watch_thread = threading.Thread(target=heartbeat, daemon=True)
        self.watch_thread.start()
        deadline = time.monotonic() + 5
        while not (self.session_dir / 'ready').exists():
            if self.watch.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError('独立看门狗启动失败。')
            time.sleep(0.05)

    def power_on(self, key):
        if self.readonly:
            raise RuntimeError('只读模式不会上电。')
        status = self.healthy()
        if self.owned is not None or status.powered_mask != 0 or status.state != 0:
            raise RuntimeError('请先 off；仅在全部未上电且空闲时，接管一个分区。')
        part = PARTS[key]
        # Refuse to energize a partition with contradictory feedback/limits.
        q = self.angles(key)
        lo, hi = self.limits(key)
        plan_joint(q, lo, hi, 1, '+0')
        self.require_motion_heartbeat()
        self.start_watchdog()
        self.original_mode = status.robot_mode
        self.owned = key
        self.write_session(part)  # arm before the power request, including timeout paths
        try:
            self.call('set_robot_mode', 'SetRobotMode', robot_mode=part.mode)
            self.call('set_motion_profile', 'SetMotionProfile', part=part.part, profile=1)
            self.call('power_change', 'PowerChange', accepted_codes=(0, -3), power_on=True, group=part.group)
            deadline = time.monotonic() + 4
            while self.get('/inex/system_status').powered_mask != part.mask:
                if time.monotonic() > deadline:
                    raise RuntimeError(f'上电掩码与 {part.label} 不一致；头部 group=4 属外部组，禁止回退到整机上电。')
                time.sleep(0.02)
            self.guard(key)
            print(f'{part.label} 已上电。退出或 off 会停止并下电该分区。', flush=True)
        except BaseException:
            self.power_off()
            raise

    def stop(self):
        self.motion_keepalive = False
        self.motion_heartbeat_confirmed = False
        self.motion_token_missing = False
        self.motion_token_deadline = 0.
        if self.readonly:
            raise RuntimeError('只读模式不会发送停止请求。')
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.call('stop_motion', 'StopMotion')

    def power_off(self):
        if self.owned is None:
            return
        part = PARTS[self.owned]
        errors = []
        try:
            self.stop()
        except Exception as exc:
            errors.append(str(exc))
        try:
            self.call('power_change', 'PowerChange', accepted_codes=(0, -3), power_on=False, group=part.group)
            deadline = time.monotonic() + 4
            while self.get('/inex/system_status').powered_mask & part.mask:
                if time.monotonic() > deadline:
                    raise RuntimeError('下电反馈未确认')
                time.sleep(0.02)
            self.owned = None
            self.write_session(None)
            if self.get('/inex/system_status').powered_mask == 0:
                self.call('set_robot_mode', 'SetRobotMode', robot_mode=self.original_mode)
            print(part.label + ' 已下电。', flush=True)
        except Exception as exc:
            errors.append(str(exc))
        if errors:
            raise RuntimeError('清理异常：' + '; '.join(errors))

    def guard(self, key, baseline=None, target=None, axis=None):
        status = self.healthy()
        part = PARTS[key]
        if self.owned is None:
            raise RuntimeError('所选分区尚未由本会话上电，请先输入 on。')
        if self.owned != key:
            raise RuntimeError('另一个分区仍由本会话上电，请先 off，再对所选分区 on。')
        if status.powered_mask != part.mask or status.robot_mode != part.mode or status.profile != 1:
            raise RuntimeError('分区上电/模式已变化，停止本次控制。')
        if self.watch is None or self.watch.poll() is not None:
            raise RuntimeError('独立看门狗失效。')
        if baseline is not None:
            q = self.angles(key)
            for i, (value, origin, end) in enumerate(zip(q, baseline, target)):
                low, high = sorted((origin, end))
                if value < low - 0.75 or value > high + 0.75:
                    raise RuntimeError(f'第 {i+1} 轴偏离预期轨迹超过 0.75°。')
        self.renew_motion_heartbeat()

    def require_motion_heartbeat(self):
        """Check the bridge before power-on; do not extend the vendor timeout."""
        from rosidl_runtime_py.utilities import get_service
        name = 'send_single_point_heartbeat'
        try:
            if name not in self.clients:
                cls = get_service('inex_ros2_interface/srv/SendSinglePointHeartbeat')
                self.clients[name] = (cls, self.node.create_client(cls, '/inex/' + name))
            if not self.clients[name][1].wait_for_service(timeout_sec=1):
                raise RuntimeError('service unavailable')
        except Exception as exc:
            raise RuntimeError('ROS 驱动缺少单点运动心跳桥接，请安装 robot_demo/driver_patch 后重启驱动；禁止上电运动。') from exc

    def renew_motion_heartbeat(self):
        # Called by the motion guard, never by an unconditional background loop.
        # WebRobot.healthy() checks the lease/STOP latch before reaching here.
        if not self.motion_keepalive or self.readonly or self.owned is None:
            return
        now = time.monotonic()
        missing = getattr(self, 'motion_token_missing', False)
        deadline = getattr(self, 'motion_token_deadline', 0.)
        if missing and now >= deadline:
            raise MotionTokenError('单点运动未获得有效 token（心跳 code=1）；控制器可能已拒绝运动，请检查动作结果及厂家报警。')
        if now - self.last_motion_heartbeat < (.05 if missing else .2):
            return
        response = self.call('send_single_point_heartbeat', 'SendSinglePointHeartbeat', timeout=.5, accepted_codes=(0, 1))
        # Goal acceptance precedes the detached driver's SDK call. A missing token
        # is only provisional during this command's bounded startup window; after
        # the first published heartbeat it is always a failure, even within 300 ms.
        if response.code == 1:
            if getattr(self, 'motion_heartbeat_confirmed', False) or time.monotonic() >= deadline:
                raise MotionTokenError('单点运动心跳丢失有效 token（code=1）；停止本次动作，请检查控制器报警及驱动日志。')
            self.motion_token_missing = True
        else:
            self.motion_heartbeat_confirmed = True
            self.motion_token_missing = False
        self.last_motion_heartbeat = time.monotonic()

    def wait_motion_result(self, future, seconds, guard):
        """Preserve native motion rejections instead of masking them with code=1."""
        self.motion_keepalive = True
        self.last_motion_heartbeat = 0.
        self.motion_heartbeat_confirmed = False
        self.motion_token_missing = False
        self.motion_token_deadline = time.monotonic() + .3

        def check_result():
            if future.done():
                result = future.result()
                if result.status != 4 or not result.result.success or result.result.code != 0:
                    self.motion_keepalive = False
                    code, message = result.result.code, result.result.message
                    hint = ('；控制器未允许此次运动，碰撞报警锁存也会导致此拒绝。'
                            '请核对厂家报警，现场确认接触已解除后手动报警复位'
                            if code == 1 or message == 'move_to: motion command rejected' else '')
                    raise RuntimeError(f'/inex/move_to 动作失败：status={result.status}, code={code}, message={message}{hint}')
        def action_guard():
            check_result()
            try:
                guard()
            except MotionTokenError:
                # The SDK rejection can arrive while a heartbeat RPC is in flight.
                check_result()
                raise

        try:
            return self.wait_future(future, seconds, action_guard)
        except BaseException:
            self.motion_keepalive = False
            raise

    def move(self, key, axis, expression, speed, max_step, motion_timeout=30):
        self.guard(key)
        q = self.angles(key)
        lo, hi = self.limits(key)
        target = plan_joint(q, lo, hi, axis, expression, max_step)
        if abs(target[axis-1] - q[axis-1]) < 1e-5:
            print('目标与当前位置相同。')
            return
        from rclpy.action import ActionClient
        from inex_ros2_interface.action import MoveTo
        client = ActionClient(self.node, MoveTo, '/inex/move_to')
        try:
            if not client.wait_for_server(timeout_sec=1):
                raise RuntimeError('/inex/move_to 不可用。')
            goal = MoveTo.Goal(part=PARTS[key].part, motion_type=0, speed_scale=validate_speed(speed))
            for other, part in PARTS.items():
                values = target if other == key else self.angles(other)
                setattr(goal, part.goal_field, values + [0.0] * (part.capacity - len(values)))
            current = self.angles(key)
            if max(abs(a-b) for a, b in zip(current, q)) > 0.2:
                raise RuntimeError('生成目标期间姿态变化，请重新读取并输入命令。')
            guard = lambda: self.guard(key, q, target, axis)
            print(f'{PARTS[key].label} J{axis}: {q[axis-1]:.3f}° → {target[axis-1]:.3f}°，速度比例 {speed:g}', flush=True)
            # Do not guard a send future after completion until the handle has been
            # stored: even a simultaneous fault must leave a cancellable handle.
            motion_deadline = time.monotonic()+motion_timeout
            self.goal_handle = self.wait_future(client.send_goal_async(goal), 3)
            if not self.goal_handle.accepted:
                raise RuntimeError('运动请求被拒绝。')
            result = self.wait_motion_result(self.goal_handle.get_result_async(), max(0.,motion_deadline-time.monotonic()), guard)
            if result.status != 4 or not result.result.success or result.result.code != 0:
                raise RuntimeError('动作失败：' + str(result.result))
            endpoint = wait_for_endpoint(lambda:self.angles(key),target,guard,
                                         max(0.,motion_deadline-time.monotonic()))
            actual = endpoint['measured_deg']
            error = endpoint['maximum_joint_error_deg']
            print(f'完成，J{axis} 反馈 {actual[axis-1]:.3f}°；分区最大误差 {error:.3f}°。', flush=True)
        except BaseException:
            self.power_off()
            raise
        finally:
            self.motion_keepalive = False
            self.goal_handle = None
            client.destroy()

    def gripper_init(self, side):
        # Initialization is a user command because vendor initialization may move jaws.
        self.call('init_gripper', 'InitGripper', timeout=20, side=side)
        self.grippers_initialized.add(side)
        self.call('set_gripper_force_speed', 'SetGripperForceSpeed', side=side, force=20, speed=10)
        self.gripper_configured.add(side)
        self.call('set_gripper_publish_frequency', 'SetGripperPublishFrequency', frequency_hz=10)
        print('夹爪初始化成功，力 20%、速度 10%，状态发布 10 Hz。')

    def gripper_open(self, side, value):
        if self.readonly:
            raise RuntimeError('只读模式不会发送夹爪命令。')
        if side not in self.grippers_initialized or side not in self.gripper_configured:
            raise RuntimeError('请先选择夹爪并执行 init，成功后才能设置开口。')
        opening = validate_opening(value)
        from control_msgs.msg import GripperCommand
        label = 'left' if side == 1 else 'right'
        topic = f'/motion_ctl/gripper/{label}'
        if topic not in self.publishers:
            self.publishers[topic] = self.node.create_publisher(GripperCommand, topic, 10)
        publisher = self.publishers[topic]
        deadline = time.monotonic() + 2
        while publisher.get_subscription_count() == 0:
            if time.monotonic() > deadline:
                raise RuntimeError('夹爪命令无订阅者。')
            time.sleep(0.05)
        self.healthy()
        publisher.publish(GripperCommand(position=opening, max_effort=0.0))
        print(f'已发送夹爪开口 {opening:g}%。该接口异步下发；不把缓存状态视作硬件执行确认。')

    def close(self):
        if self.owned is not None:
            try:
                self.power_off()
            except Exception as exc:
                print(str(exc), file=sys.stderr)
        self.watch_stop.set()
        if self.watch_thread:
            self.watch_thread.join(timeout=1)
        if self.watch is not None:
            os.close(self.watch_fd)  # EOF makes watchdog stop/power off if still armed
            try:
                self.watch.wait(timeout=1 if self.owned is not None else 5)
            except subprocess.TimeoutExpired:
                print('看门狗独立处理剩余清理；日志：' + str(self.session_dir), file=sys.stderr)
        self.executor.shutdown(timeout_sec=2)
        self.spin_thread.join(timeout=2)
        self.node.destroy_node()


def run_watchdog(fd, directory):
    """Independent process. An orphaned driver must not leave our joint part powered."""
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rosidl_runtime_py.utilities import get_service
    directory = Path(directory)
    rclpy.init(args=['--ros-args', '--log-level', 'error'], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('inex_manual_watchdog_' + str(os.getpid()))
    (directory / 'ready').touch()
    last = time.monotonic()
    try:
        while True:
            ready, _, _ = select.select([fd], [], [], 0.2)
            if ready:
                if not os.read(fd, 1024):
                    break
                last = time.monotonic()
            if time.monotonic() - last > 2.5:
                break
        state = json.loads((directory / 'session.json').read_text())
        try:
            from .joint_control_core import cleanup_watchdog_groups
        except ImportError:
            from joint_control_core import cleanup_watchdog_groups
        def request_once(name, typ, fields, attempt):
            cls = get_service('inex_ros2_interface/srv/' + typ)
            client = node.create_client(cls, '/inex/' + name)
            try:
                if not client.wait_for_service(timeout_sec=2): raise RuntimeError('service unavailable')
                req = cls.Request()
                for key, value in fields.items(): setattr(req, key, value)
                future = client.call_async(req)
                rclpy.spin_until_future_complete(node, future, timeout_sec=3)
                print('watchdog', attempt, name, fields, str(future.result()) if future.done() else 'timeout', flush=True)
            finally: node.destroy_client(client)
        for error in cleanup_watchdog_groups(state, request_once): print('watchdog cleanup error:', error, flush=True)
    finally:
        os.close(fd)
        node.destroy_node()
        rclpy.shutdown()


def show(robot, key, axis):
    if key in ('gl', 'gr'):
        side = 'left' if key == 'gl' else 'right'
        print(('左' if key == 'gl' else '右') + '夹爪：开口 0～100%；先 init，再 open 目标百分比。')
        try:
            msg = robot.get(f'/motion_ctl/gripper/{side}/state', 2)
            print('最近发布的开口值：', list(msg.position), '（驱动可能发布缓存值）')
        except RuntimeError:
            print('尚无新鲜夹爪状态；init 会启用状态发布。')
        return
    q, (lo, hi) = robot.angles(key), robot.limits(key)
    print(f'{PARTS[key].label}：{len(q)} 个有效轴，单位 °')
    if key == 'b':
        print('J1～J3 联动影响高度；J4 主要侧倾，J5 主要转腰。整体升高使用 waist_control.sh。')
    for i, (value, low, high) in enumerate(zip(q, lo, hi), 1):
        mark = '>' if i == axis else ' '
        warn = '  [反馈超限，禁止动作]' if not low <= value <= high else ''
        print(f'{mark} J{i}: {value:10.3f}°   [{low:9.3f}, {high:9.3f}]  {robot.names[key][i-1]}{warn}')


def interactive(robot, speed, max_step):
    key, axis = 'l', 1
    print('iNex 手动关节控制。启动不自动上电。' + ('当前为只读模式。' if robot.readonly else ''))
    print(HELP)
    show(robot, key, axis)
    while True:
        try:
            label = PARTS[key].label if key in PARTS else ('左夹爪' if key == 'gl' else '右夹爪')
            command = input(f'[{label}' + (f' J{axis}' if key in PARTS else '') + '] > ').strip()
        except (EOFError, KeyboardInterrupt):
            print('\n退出。')
            return
        if not command:
            continue
        try:
            words = shlex.split(command)
            if not words:
                continue
            name = words[0].lower()
            if name in ('q', 'quit', 'exit', 'help', 'show', 'status', 'on', 'off', 'stop', 'init') and len(words) != 1:
                raise ValueError('该命令不接受额外参数。')
            if name in ('q', 'quit', 'exit'):
                return
            if name in PARTS or name in ('gl', 'gr'):
                if len(words) != 1:
                    raise ValueError('分区命令不需要参数。')
                key, axis = name, 1
                show(robot, key, axis)
            elif name == 'help':
                print(HELP)
            elif name == 'show':
                show(robot, key, axis)
            elif name == 'status':
                print(json.dumps(robot.snapshot(), ensure_ascii=False, indent=2))
            elif name == 'j' and len(words) == 2 and key in PARTS:
                selected = int(words[1])
                if not 1 <= selected <= robot.dof[key]:
                    raise ValueError(f'有效轴号：1～{robot.dof[key]}')
                axis = selected
                show(robot, key, axis)
            elif name == 'speed' and len(words) == 2:
                speed = validate_speed(words[1])
                print(f'关节速度比例：{speed:g}')
            elif name == 'on' and key in PARTS:
                robot.power_on(key)
            elif name == 'off':
                robot.power_off()
            elif name == 'stop':
                robot.stop()
                print('已请求停止关节运动。夹爪没有经验证的独立停止接口。')
            elif name == 'init' and key in ('gl', 'gr'):
                robot.gripper_init(1 if key == 'gl' else 2)
            elif name == 'open' and len(words) == 2 and key in ('gl', 'gr'):
                robot.gripper_open(1 if key == 'gl' else 2, words[1])
            elif name == 'force' and len(words) == 3 and key in ('gl', 'gr'):
                side = 1 if key == 'gl' else 2
                if side not in robot.grippers_initialized:
                    raise RuntimeError('请先 init。')
                force, grip_speed = finite_number(words[1]), finite_number(words[2])
                if not force.is_integer() or not grip_speed.is_integer() or not 20 <= force <= 100 or not 1 <= grip_speed <= 100:
                    raise ValueError('力必须为 20～100 的整数，速度必须为 1～100 的整数。')
                robot.call('set_gripper_force_speed', 'SetGripperForceSpeed', side=side, force=int(force), speed=int(grip_speed))
                robot.gripper_configured.add(side)
                print('夹爪力/速度已设置。')
            elif command[0] in '+-=' and key in PARTS:
                if robot.readonly:
                    q = robot.angles(key)
                    lo, hi = robot.limits(key)
                    target = plan_joint(q, lo, hi, axis, command, max_step)
                    print(f'[只读预览，无指令下发] J{axis}: {q[axis-1]:.3f}° → {target[axis-1]:.3f}°')
                else:
                    robot.move(key, axis, command, speed, max_step)
            else:
                print('命令或参数不正确，输入 help 查看用法。')
        except KeyboardInterrupt:
            print('\n当前等待已中断。')
            if key in ('gl', 'gr'):
                print('夹爪服务可能仍在驱动中执行，软件 stop 不保证停止夹爪。')
            if robot.owned is not None:
                robot.power_off()
        except (ValueError, RuntimeError, TimeoutError) as exc:
            print('未完成：' + str(exc), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='仅读取全部轴数/状态/软限位，以 JSON 输出后退出')
    parser.add_argument('--read-only', action='store_true', help='只读菜单；角度命令仅预览，所有写入均禁止')
    parser.add_argument('--speed', type=validate_speed, default=0.02)
    parser.add_argument('--max-step-deg', type=finite_number, default=2.0)
    parser.add_argument('--watchdog', type=int, help=argparse.SUPPRESS)
    parser.add_argument('--session-dir', help=argparse.SUPPRESS)
    args = parser.parse_args()
    if not 0 < args.max_step_deg <= 10:
        parser.error('--max-step-deg 必须大于 0 且不超过 10')
    if args.watchdog is not None:
        run_watchdog(args.watchdog, args.session_dir)
        return
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    # Keep ROS alive on Ctrl+C so cancellation/stop/power-off can still use it.
    # rclpy's default SIGINT handler shuts down the context before cleanup.
    rclpy.init(args=['--ros-args', '--log-level', 'error'], signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    robot = None
    lock_file = None
    try:
        if not (args.check or args.read_only):
            lock_file = open('/tmp/inex_manual_control.lock', 'a')
            try:
                fcntl.flock(lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise RuntimeError('已有手动控制脚本运行，请先退出另一个会话。')
        robot = Robot(readonly=args.check or args.read_only)
        signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
        signal.signal(signal.SIGHUP, lambda *_: sys.exit(0))
        if args.check:
            print(json.dumps(robot.snapshot(), ensure_ascii=False, indent=2))
        else:
            interactive(robot, args.speed, args.max_step_deg)
    except (RuntimeError, ValueError, OSError, TimeoutError) as exc:
        print('错误：' + str(exc), file=sys.stderr)
        return 1
    finally:
        if robot is not None:
            robot.close()
        if lock_file:
            lock_file.close()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
