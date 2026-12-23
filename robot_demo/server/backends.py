"""Hardware adapter and a deterministic mock; importing this module needs no ROS."""
from dataclasses import dataclass
from io import BytesIO
import copy
import json
import math
from pathlib import Path
import threading
import time

from robot_smoke.joint_control_core import PARTS, plan_joint, validate_opening, validate_speed
from .waist import WaistPlanner


@dataclass(frozen=True)
class Frame:
    jpeg: bytes
    at: float
    sequence: int


def depth_preview(message):
    """Display-only raw optical Z, 0–3 m. Keep invalid pixels black."""
    import cv2
    import numpy as np
    if message.encoding not in ('16UC1','32FC1'):raise ValueError('不支持深度编码 '+message.encoding)
    dtype=np.dtype(('>' if message.is_bigendian else '<')+('u2' if message.encoding=='16UC1' else 'f4'))
    raw=np.frombuffer(message.data,np.uint8).reshape(message.height,message.step)
    z=raw[:,:message.width*dtype.itemsize].copy().view(dtype).reshape(message.height,message.width).astype(np.float32)
    if message.encoding=='16UC1':z*=.001
    good=np.isfinite(z)&(z>0)
    scaled=np.uint8(np.clip(np.where(good,z,0),0,3)/3*255)
    visual=cv2.applyColorMap(scaled,cv2.COLORMAP_TURBO);visual[~good]=0
    return visual


class BaseBackend:
    def __init__(self, settings):
        self.settings = settings
        self.abort = threading.Event()
        self.lease_deadline = 0.0
        self.power_policy = 'switch'
        self.retained_parts = set()
        self.exclusive_body = False
        self.frames = {}
        self.frame_lock = threading.Lock()
        self.camera_errors = {}
        self.waist = None
        self.waist_error = None
        self.last_lift_report = None
        self.endpoint = None
        self.perception = None
        self.endpoint_error = self.perception_error = None
        self.last_endpoint_report = None
        self.arm_reset = None
        self.arm_reset_error = None
        self.last_arm_reset_report = None
        self.emit = lambda *args,**kwargs: None

    @property
    def owned_parts(self):
        if self.power_policy == 'retain' and not self.exclusive_body: return set(self.retained_parts)
        return {self.owned} if self.owned is not None else set()

    def owns(self, part): return part in self.owned_parts

    def configure_power_policy(self, policy):
        if policy not in ('switch', 'retain'): raise ValueError('未知上电策略')
        if self.owned is not None or self.owned_parts: raise RuntimeError('修改上电策略前必须全部下电')
        self.power_policy = policy

    def init_features(self):
        try:
            from .endpoint import EndpointPlanner
            self.endpoint = EndpointPlanner(self)
        except Exception as exc: self.endpoint_error = str(exc)
        try:
            from .arm_reset import ArmReset
            if self.endpoint is None: raise ValueError(self.endpoint_error)
            self.arm_reset = ArmReset(self)
        except Exception as exc: self.arm_reset_error = str(exc)
        try:
            from .perception import HeadPerception
            if self.endpoint is None: raise ValueError(self.endpoint_error)
            self.perception = HeadPerception(self)
        except Exception as exc: self.perception_error = str(exc)

    def move_endpoint(self, plan_id, speed):
        self.check_abort()
        plan = self.endpoint.validate(plan_id, consume=True)
        if not self.owns(plan['part']): raise RuntimeError('请先给预览对应的手臂上电')
        self.last_endpoint_report = {'plan': plan, 'endpoint_verified': False,
                                     'segment_count': plan['segment_count'], 'completed_segments': 0,
                                     'current_segment': 0, 'phase': 'running', 'segments': []}
        try:
            for segment in plan['segments']:
                record = {'index': segment['index'], 'endpoint_verified': False, 'phase': 'checking_start'}
                self.last_endpoint_report['segments'].append(record)
                self.last_endpoint_report['current_segment'] = segment['index']
                self.emit('INFO','motion','开始执行末端分段',index=segment['index'],segments=plan['segment_count'],part=plan['part'])
                self.check_abort()
                self.endpoint.validate_segment_start(segment)
                self.check_abort()
                record['phase'] = 'moving'
                feedback = self._execute_endpoint(segment, speed)
                if feedback is not None:
                    record['joint_feedback'] = feedback
                    self.last_endpoint_report['joint_feedback'] = feedback
                self.check_abort()
                _, _, measured = self.endpoint.measured(plan['part'], segment['target']['tcp_offset_mm'])
                error = math.dist(measured['xyz_mm'], segment['target']['xyz_mm'])
                from scipy.spatial.transform import Rotation
                ori = math.degrees((Rotation.from_quat(measured['quaternion_xyzw']).inv()*Rotation.from_quat(segment['target']['quaternion_xyzw'])).magnitude())
                record.update(measured=measured, position_error_mm=error, rotation_error_deg=ori)
                self.last_endpoint_report.update(measured=measured, position_error_mm=error, rotation_error_deg=ori)
                if error > 2 or ori > .5:
                    raise RuntimeError(f'第 {segment["index"]} 段末端反馈未到位：{error:.3f} mm / {ori:.3f}°；剩余段已取消')
                self.check_abort()
                record.update(endpoint_verified=True, phase='verified')
                self.last_endpoint_report['completed_segments'] += 1
                self.emit('INFO','motion','末端分段实际到位',index=segment['index'],position_error_mm=round(error,3),rotation_error_deg=round(ori,3))
            self.last_endpoint_report['endpoint_verified'] = True
            self.last_endpoint_report['phase'] = 'verified'
            return copy.deepcopy(self.last_endpoint_report)
        except Exception as exc:
            self.last_endpoint_report['error'] = str(exc)
            self.last_endpoint_report['phase'] = 'failed'
            self.last_endpoint_report['remaining_segments_cancelled'] = plan['segment_count']-self.last_endpoint_report['completed_segments']
            if self.last_endpoint_report['segments']:
                self.last_endpoint_report['segments'][-1].update(error=str(exc), phase='failed')
            raise
        finally:
            self.last_endpoint_report['recorded_at_unix'] = time.time()
            try:
                directory = Path(__file__).resolve().parent.parent/'artifacts/endpoint_moves'
                directory.mkdir(parents=True, exist_ok=True)
                (directory/f'endpoint_{time.time_ns()}.json').write_text(json.dumps(self.last_endpoint_report, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
            except Exception as exc: self.last_endpoint_report['record_error'] = str(exc)

    def waist_state(self, q):
        try:
            if self.waist is None: raise RuntimeError(self.waist_error or '腰腿模型未就绪')
            return self.waist.state(q)
        except Exception as exc:
            return {'available': False, 'error': str(exc), 'active': False}

    def check_abort(self):
        if self.abort.is_set() or time.monotonic() > self.lease_deadline:
            raise RuntimeError('控制已停止或控制租约已失效')

    def gripper_open(self, side, opening):
        raise NotImplementedError

    def frame(self, camera):
        with self.frame_lock:
            return self.frames.get(camera)

    def camera_state(self):
        now = time.monotonic()
        cameras={**self.settings.cameras,'head_depth':{'label':'头部深度','topic':'/camera/head/depth/image_raw'}}
        return {key: {
            **info,
            'available': bool(self.frame(key) and now - self.frame(key).at < 2),
            'age_ms': round((now - self.frame(key).at) * 1000) if self.frame(key) else None,
            'error': self.camera_errors.get(key),
        } for key, info in cameras.items()}


class MockBackend(BaseBackend):
    """A visibly labelled software simulator. Never imported as a hardware fallback."""
    def __init__(self, settings):
        super().__init__(settings)
        self.lock = threading.RLock()
        self.owned = None
        self.state = 0
        self.mode = 3
        self.grippers = {'l': 100.0, 'r': 100.0}
        self.waist = WaistPlanner(Path(__file__).resolve().parent.parent/'models/waist.urdf')
        self.parts = {}
        for key, part in PARTS.items():
            dof = {'l': 7, 'r': 7, 'h': 3, 'b': 5}[key]
            lower, upper = [-170.] * dof, [170.] * dof
            q = [0.] * dof
            if key == 'b':
                lower, upper = [-36., -94., -5., -20., -165.], [0., 0., 88., 20., 165.]
                q = [-3., -12., 5., 0., 0.]
            self.parts[key] = dict(label=part.label, dof=dof, names=[f'{part.prefix}_{i+1}' for i in range(dof)], degrees=q, lower_deg=lower, upper_deg=upper)
        self.stop_frames = threading.Event()
        self.camera_thread = threading.Thread(target=self._images, daemon=True)
        self.camera_thread.start()
        self.init_features()

    def _execute_endpoint(self, plan, speed):
        key=plan['part'];start=plan['start_deg'];target=plan['target_deg']
        try:
            with self.lock:self.state=2
            for i in range(1,31):
                self.check_abort()
                with self.lock:self.parts[key]['degrees']=[a+(b-a)*i/30 for a,b in zip(start,target)]
                time.sleep(.02)
        finally:
            with self.lock:self.state=1 if self.owned is not None else 0

    def _images(self):
        from PIL import Image, ImageDraw
        seq = 0
        while not self.stop_frames.is_set():
            seq += 1
            for n, key in enumerate((*self.settings.cameras,'head_depth')):
                image = Image.new('RGB', (640, 360), (17 + 8*n, 30 + 5*n, 48 + 7*n))
                draw = ImageDraw.Draw(image)
                for x in range(0, 640, 40): draw.line((x, 0, x, 360), fill=(40, 55, 73))
                for y in range(0, 360, 40): draw.line((0, y, 640, y), fill=(40, 55, 73))
                x = 100 + (seq * 5) % 430
                draw.ellipse((x-24, 156, x+24, 204), fill=(55, 195, 173))
                draw.text((24, 24), 'MOCK / '+key, fill=(230, 239, 249), font_size=24)
                draw.text((24, 318), f'Frame {seq:06d}    {time.strftime("%H:%M:%S")}', fill=(180, 199, 219), font_size=17)
                data = BytesIO(); image.save(data, 'JPEG', quality=75)
                with self.frame_lock: self.frames[key] = Frame(data.getvalue(), time.monotonic(), seq)
            self.stop_frames.wait(1 / self.settings.camera_hz)

    def snapshot(self):
        with self.lock:
            parts = copy.deepcopy(self.parts)
            for p in parts.values():
                p['out_of_limits'] = [i+1 for i, (q, lo, hi) in enumerate(zip(p['degrees'], p['lower_deg'], p['upper_deg'])) if not lo <= q <= hi]
            return dict(ready=True, healthy=True, feedback_age_ms=0, state=self.state, session_phase=0,
                        powered_mask=sum(PARTS[key].mask for key in self.owned_parts),
                        robot_mode=self.mode, profile=1, parts=parts,
                        grippers={'l': {'opening': self.grippers['l']}, 'r': {'opening': self.grippers['r']}},
                        diagnostics='MOCK：模拟反馈', cameras=self.camera_state(), waist=self.waist_state(parts['b']['degrees']))

    def preview_lift(self, height, guard=None):
        with self.lock:
            p = copy.deepcopy(self.parts['b'])
        plan, checks = self.waist.plan(p['degrees'], p['lower_deg'], p['upper_deg'], height, guard)
        return plan, checks

    def lift(self, height, speed):
        self.last_lift_report = None
        self.check_abort()
        if self.owned is not None: raise RuntimeError('整体抬升前请先下电当前分区')
        plan, checks = self.preview_lift(height, self.check_abort)
        self.check_abort()
        self.waist.origin = plan['start_position_m'][2]*100
        self.waist.report = {'height_cm': height, 'trajectory_checks': checks, 'motions': []}
        self.waist.active = True
        try:
            self.exclusive_body = True
            self.power_on('b')
            for segment in checks['segments']:
                self.check_abort()
                with self.lock: self.state = 2
                for i in range(1, 21):
                    self.check_abort()
                    with self.lock:
                        self.parts['b']['degrees'] = [a+(b-a)*i/20 for a,b in zip(segment['start_deg'],segment['target_deg'])]
                    time.sleep(.015)
                self.waist.report['motions'].append({'maximum_joint_error_deg': 0., 'measured_lift_m': segment['end_height_m'],
                                                   'endpoint_verified': True, 'phase': 'verified'})
            return {**self.waist.summary(plan, checks), 'measured_lift_cm': height, 'simulated': True}
        finally:
            try: self.power_off()
            finally:
                if self.power_policy == 'retain' and self.owned is not None: self.retained_parts.add(self.owned)
                self.exclusive_body = False
            self.waist.last_lift_cm = self.waist.model.fk(self.parts['b']['degrees'])[2][3]*100-self.waist.origin
            self.waist.active = False
            self.last_lift_report = copy.deepcopy(self.waist.report)

    def power_on(self, key):
        self.check_abort()
        with self.lock:
            retaining = self.power_policy == 'retain' and not self.exclusive_body
            if self.owned and not retaining:
                raise RuntimeError('请先下电当前分区')
            p = self.parts[key]
            plan_joint(p['degrees'], p['lower_deg'], p['upper_deg'], 1, '+0')
            if retaining: self.retained_parts.add(key)
            self.owned = key; self.mode = 3 if retaining else PARTS[key].mode; self.state = 1

    def move(self, key, axis, delta, speed, max_step):
        self.check_abort()
        validate_speed(speed)
        with self.lock:
            if not self.owns(key): raise RuntimeError('请先给所选分区上电')
            p = self.parts[key]; start = p['degrees'].copy()
            target = plan_joint(start, p['lower_deg'], p['upper_deg'], axis, f'{delta:+.10f}', max_step)
            held = {k: v['degrees'].copy() for k, v in self.parts.items() if k != key}
            self.state = 2
        try:
            for i in range(1, 21):
                self.check_abort()
                with self.lock:
                    if any(max(abs(a-b) for a,b in zip(self.parts[k]['degrees'], q)) > .25 for k,q in held.items()):
                        raise RuntimeError('非控制分区反馈变化超过 0.25°')
                    self.parts[key]['degrees'] = [a+(b-a)*i/20 for a,b in zip(start,target)]
                time.sleep(0.015)
        finally:
            with self.lock: self.state = 1 if self.owned is not None else 0
        return {'target_deg': target, 'actual_deg': target, 'simulated': True}

    def gripper_open(self, side, opening):
        self.check_abort()
        opening = validate_opening(opening)
        with self.lock: self.grippers[side] = opening
        return {'side': side, 'opening': opening, 'initialized': True, 'simulated': True}

    def power_off(self):
        with self.lock: self.retained_parts.clear(); self.owned = None; self.mode = 3; self.state = 0

    def emergency_stop(self):
        self.abort.set()

    def close(self):
        self.abort.set(); self.power_off()
        self.stop_frames.set(); self.camera_thread.join(timeout=2)


def create_ros_backend(settings):
    """Keep ROS imports lazy so local clients and tests do not need ROS packages."""
    import fcntl
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from robot_smoke.manual_joint_control import Robot
    from robot_smoke.raise_waist import LiftRobot, pose_from_transform

    class WebRobot(LiftRobot):
        def __init__(self, backend):
            self.backend = backend
            self.client_creation_lock = threading.Lock()
            self.power_session = None
            super().__init__(readonly=settings.read_only)
            from .power_session import RetainedPowerSession
            self.power_session = RetainedPowerSession(self)

        def write_session(self, part):
            if self.power_session is not None and self.power_session.enabled:
                return self.power_session.write_watchdog()
            return super().write_session(part)

        def power_on(self, key):
            if self.power_session.enabled: return self.power_session.power_on(key)
            return super().power_on(key)

        def call(self, name, typ, timeout=5, accepted_codes=(0,), **kwargs):
            # STOP and cleanup remain available after cancellation. All other writes
            # must observe the latch, including a power request not yet submitted.
            if name in ('set_robot_mode', 'set_motion_profile') or (name == 'power_change' and kwargs.get('power_on')):
                if not (name == 'set_robot_mode' and self.owned is None):
                    self.backend.check_abort()
            # Create clients before releasing the lock; concurrent stop uses a
            # distinct service/client and must not wait behind a motion request.
            from rosidl_runtime_py.utilities import get_service
            with self.client_creation_lock:
                if name not in self.clients:
                    cls = get_service('inex_ros2_interface/srv/' + typ)
                    self.clients[name] = (cls, self.node.create_client(cls, '/inex/' + name))
            return super().call(name, typ, timeout, accepted_codes, **kwargs)

        def healthy(self):
            if self.owned is not None:
                self.backend.check_abort()  # also gates the independent watchdog heartbeat
            status = super().healthy()
            if self.power_session is not None and self.power_session.enabled and self.power_session.parts and not self.backend.transition:
                self.power_session.validate_status(status)
            return status

        def guard(self, *args, **kwargs):
            self.backend.check_abort()
            if self.power_session.enabled: return self.power_session.guard(*args, **kwargs)
            return super().guard(*args, **kwargs)

        def prepare_body(self, plan):
            self.backend.check_abort()
            self.backend.transition = True
            try: return super().prepare_body(plan)
            finally: self.backend.transition = False

        def power_off(self):
            self.backend.transition = True
            try:
                if self.power_session.enabled: return self.power_session.power_off()
                return super().power_off()
            finally: self.backend.transition = False

    class RosBackend(BaseBackend):
        def __init__(self):
            super().__init__(settings)
            self.file_lock = open('/tmp/inex_manual_control.lock', 'a')
            try:
                fcntl.flock(self.file_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                self.file_lock.close()
                raise RuntimeError('已有手动/腰腿控制程序运行，请退出后启动服务')
            rclpy.init(args=['--ros-args', '--log-level', 'error'], signal_handler_options=SignalHandlerOptions.NO)
            self.robot = None
            self.transition = False
            self.stop_frames = threading.Event()
            self.image_lock = threading.Lock()
            self.images = {}
            try:
                self.robot = WebRobot(self)
                try: self.waist = WaistPlanner(settings.waist_urdf)
                except Exception as exc: self.waist_error = str(exc)
                self.cached_limits = {k: self.robot.limits(k) for k in PARTS}
                self.image_subs = []
                for key, info in {**settings.cameras,'head_depth':{'topic':'/camera/head/depth/image_raw'}}.items():
                    def receive(msg, key=key):
                        with self.image_lock: self.images[key] = (time.monotonic(), msg)
                    self.image_subs.append(self.robot.node.create_subscription(Image, info['topic'], receive, qos_profile_sensor_data))
                self.camera_thread = threading.Thread(target=self._encode_images, daemon=True)
                self.camera_thread.start()
                self.init_features()
            except BaseException:
                if self.robot: self.robot.close()
                rclpy.shutdown(); self.file_lock.close()
                raise

        @property
        def owned(self):
            return self.robot.owned

        @property
        def owned_parts(self):
            session = self.robot.power_session
            return set(session.parts) if session.enabled else ({self.owned} if self.owned is not None else set())

        def configure_power_policy(self, policy):
            self.robot.power_session.configure(policy)
            self.power_policy = policy

        def _encode_images(self):
            import cv2
            import numpy as np
            seen = {}
            while not self.stop_frames.is_set():
                with self.image_lock: latest = self.images.copy()
                for key, (at, msg) in latest.items():
                    if seen.get(key) == at: continue
                    seen[key] = at
                    try:
                        if key=='head_depth':frame=depth_preview(msg)
                        else:
                            channels = {'rgb8':3, 'bgr8':3, 'rgba8':4, 'bgra8':4, 'mono8':1}.get(msg.encoding)
                            if channels is None: raise ValueError('不支持图像编码 '+msg.encoding)
                            raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
                            frame = raw[:, :msg.width*channels].reshape(msg.height, msg.width, channels)
                            if msg.encoding == 'rgb8': frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
                            elif msg.encoding == 'rgba8': frame = cv2.cvtColor(frame, cv2.COLOR_RGBA2BGR)
                            elif msg.encoding == 'bgra8': frame = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
                        if msg.width > 960: frame = cv2.resize(frame, (960, round(msg.height*960/msg.width)))
                        ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
                        if not ok: raise RuntimeError('JPEG 编码失败')
                        with self.frame_lock:
                            previous = self.frames.get(key)
                            self.frames[key] = Frame(buf.tobytes(), at, previous.sequence+1 if previous else 1)
                        self.camera_errors.pop(key, None)
                    except Exception as exc:
                        self.camera_errors[key] = str(exc)
                self.stop_frames.wait(1/settings.camera_hz)

        def snapshot(self):
            robot = self.robot
            try:
                status = robot.get('/inex/system_status')
                diagnostic = robot.get('/diagnostics')
                watchdog_exit = robot.watch.poll() if robot.watch is not None else None
                watchdog = {'started': robot.watch is not None,
                            'alive': watchdog_exit is None if robot.watch is not None else None,
                            'exit_code': watchdog_exit}
                healthy, error = True, None
                try:
                    Robot.healthy(robot)  # show hardware health even after a STOP latch
                    if watchdog['started'] and not watchdog['alive']:
                        raise RuntimeError('独立看门狗已退出；请重启机器人端 8000 控制服务后重新接管')
                    if self.owned is not None and not self.transition:
                        mask = sum(PARTS[key].mask for key in self.owned_parts)
                        mode = 3 if robot.power_session.enabled else PARTS[self.owned].mode
                        if status.powered_mask != mask or status.robot_mode != mode or status.profile != 1:
                            raise RuntimeError('会话上电分区/模式已被外部更改')
                except Exception as exc: healthy, error = False, str(exc)
                parts = {}
                for key, part in PARTS.items():
                    q = robot.angles(key); lo, hi = self.cached_limits[key]
                    parts[key] = dict(label=part.label, dof=len(q), names=robot.names[key], degrees=q,
                                      lower_deg=lo, upper_deg=hi, out_of_limits=[i+1 for i,(v,a,b) in enumerate(zip(q,lo,hi)) if not a <= v <= b])
                with robot.lock:
                    age = max(time.monotonic()-robot.latest[t][0] for t in ('/inex/system_status','/inex/joint_states','/diagnostics'))
                grippers = {}
                for side, topic in (('l', '/motion_ctl/gripper/left/state'), ('r', '/motion_ctl/gripper/right/state')):
                    try:
                        msg = robot.get(topic, max_age=2.0)
                        grippers[side] = {'opening': float(msg.position[0]) if msg.position else None}
                    except (RuntimeError, IndexError, ValueError):
                        grippers[side] = {'opening': None}
                controller = next(s for s in diagnostic.status if s.name == 'inex_controller')
                return dict(ready=True, healthy=healthy, error=error, feedback_age_ms=round(age*1000),
                            state=status.state, session_phase=status.session_phase,
                            robot_mode=status.robot_mode, powered_mask=status.powered_mask,
                            profile=status.profile, parts=parts, grippers=grippers, diagnostics=controller.message,
                            cameras=self.camera_state(), waist=self.waist_state(parts['b']['degrees']),
                            watchdog=watchdog)
            except Exception as exc:
                return dict(ready=False, healthy=False, error=str(exc), parts={}, cameras=self.camera_state())

        def power_on(self, key):
            self.check_abort()
            self.transition = True
            try: self.robot.power_on(key)
            finally: self.transition = False

        def move(self, key, axis, delta, speed, max_step):
            self.check_abort()
            session = self.robot.power_session
            if session.enabled: session.hold_positions = {p: self.robot.angles(p) for p in PARTS if p != key}
            try:
                self.robot.move(key, axis, f'{delta:+.10f}', speed, max_step, motion_timeout=900)
                return {'actual_deg': self.robot.angles(key), 'simulated': False}
            finally: session.hold_positions = None

        def gripper_open(self, side, opening):
            self.check_abort()
            opening = validate_opening(opening)
            side_num = {'l': 1, 'r': 2}[side]
            if side_num not in self.robot.grippers_initialized or side_num not in self.robot.gripper_configured:
                self.robot.gripper_init(side_num)
            self.robot.gripper_open(side_num, opening)
            return {'side': side, 'opening': opening, 'initialized': True, 'simulated': False}

        def native_fk(self, key):
            from scipy.spatial.transform import Rotation
            from robot_demo.calibration.core import homogeneous
            response=self.robot.call('calc_fk','CalcFk',part=PARTS[key].part,use_measured=True,frame_mode=0,joints=[])
            p=list(response.pose)
            return homogeneous(Rotation.from_quat(p[4:]+[p[3]]).as_matrix(),p[:3])

        def native_ik(self, key, target, seed):
            from scipy.spatial.transform import Rotation
            q=Rotation.from_matrix(target[:3,:3]).as_quat()
            response=self.robot.call('calc_ik','CalcIk',part=PARTS[key].part,use_measured_seed=False,frame_mode=0,
                pose=[*target[:3,3],q[3],*q[:3]],seed=list(seed))
            return list(response.joints)

        def _execute_endpoint(self, plan, speed):
            from rclpy.action import ActionClient
            from inex_ros2_interface.action import MoveTo
            from robot_smoke.joint_control_core import wait_for_endpoint
            from .endpoint import positions
            key=plan['part'];robot=self.robot;start=plan['start_deg'];target=plan['target_deg']
            client=ActionClient(robot.node,MoveTo,'/inex/move_to')
            def guard():
                robot.guard(key,start,target)
                q=positions(self.snapshot())
                selected=set(robot.names[key])
                if any(abs(q[n]-v)>math.radians(.25) for n,v in plan['start_positions_rad'].items() if n not in selected):
                    raise RuntimeError('非控制分区反馈变化，停止末端动作')
            try:
                self.check_abort();guard()
                if not client.wait_for_server(timeout_sec=1):raise RuntimeError('/inex/move_to 不可用')
                goal=MoveTo.Goal(part=PARTS[key].part,motion_type=0,speed_scale=speed)
                for other,p in PARTS.items():
                    values=target if other==key else robot.angles(other)
                    setattr(goal,p.goal_field,list(values)+[0.]*(p.capacity-len(values)))
                from .endpoint import SEGMENT_TIMEOUT_SECONDS
                guard();deadline=time.monotonic()+SEGMENT_TIMEOUT_SECONDS
                robot.goal_handle=robot.wait_future(client.send_goal_async(goal),3)
                if not robot.goal_handle.accepted:raise RuntimeError('控制器拒绝末端关节 PTP')
                result=robot.wait_motion_result(robot.goal_handle.get_result_async(),max(0,deadline-time.monotonic()),guard)
                if result.status!=4 or not result.result.success or result.result.code!=0:raise RuntimeError('末端动作失败：'+str(result.result))
                return wait_for_endpoint(lambda:robot.angles(key),target,guard,max(0,deadline-time.monotonic()))
            except BaseException:
                robot.stop()
                raise
            finally:
                robot.motion_keepalive=False;robot.goal_handle=None;client.destroy()

        def preview_lift(self, height, guard=None):
            if self.waist is None: raise RuntimeError(self.waist_error or '腰腿模型未就绪')
            q = self.robot.angles('b')
            lower, upper = self.robot.limits('b')
            plan, checks = self.waist.plan(q, lower, upper, height, guard)
            runtime = self.robot.call('calc_fk', 'CalcFk', part=0, use_measured=False, frame_mode=0,
                                      joints=[math.radians(x) for x in q])
            own = pose_from_transform(self.waist.model.fk(q))
            if math.dist(own[:3], runtime.pose[:3]) > 1e-6 or abs(abs(sum(a*b for a,b in zip(own[3:],runtime.pose[3:])))-1) > 1e-8:
                raise RuntimeError('URDF 正解与控制器正解不一致，禁止抬升')
            return plan, checks

        def lift(self, height, speed):
            self.last_lift_report = None
            self.check_abort()
            if self.owned is not None or self.robot.healthy().powered_mask != 0:
                raise RuntimeError('整体抬升前请先下电所有分区')
            plan, checks = self.preview_lift(height, self.check_abort)
            self.check_abort()
            lower, upper = self.robot.limits('b')
            report = {'height_cm': height, 'trajectory_checks': checks}
            self.waist.origin = plan['start_position_m'][2]*100
            self.waist.report = report
            self.waist.active = True
            self.robot.trace = []
            # The existing COM-guarded lift owns an exclusive BodyOnly session.
            # _prepare_partition(None) already confirmed all retained groups off.
            session = self.robot.power_session; retained = session.enabled
            session.enabled = False
            try:
                self.robot.lift(plan, self.waist.model, lower, upper, speed, report,
                                segment_timeout=max(90, 90*.01/speed))
                return {**self.waist.summary(plan, checks), 'measured_lift_cm': report['measured_lift_m']*100,
                        'maximum_joint_error_deg': report['maximum_joint_error_deg'], 'simulated': False}
            except Exception as exc:
                report['error'] = str(exc)
                raise
            finally:
                try: session.resume_after_exclusive(retained)
                except Exception as exc: report['watchdog_record_error'] = str(exc)
                self.waist.active = False
                self.waist.last_lift_cm = report.get('lift_after_power_off_m', report.get('measured_lift_m', 0))*100
                report['recorded_at_unix'] = time.time()
                try:
                    directory = Path(__file__).resolve().parent.parent/'artifacts/lifts'
                    directory.mkdir(parents=True, exist_ok=True)
                    path = directory/f'lift_{time.time_ns()}.json'
                    report['report_file'] = str(path)
                    temp = path.with_suffix('.tmp')
                    temp.write_text(json.dumps({'report':report,'joint_trace':self.robot.trace},ensure_ascii=False,indent=2,allow_nan=False)+'\n')
                    temp.replace(path)
                except Exception as exc:
                    report['record_error'] = str(exc)
                self.last_lift_report = copy.deepcopy(report)
                print('Lift feedback report:',json.dumps(report,ensure_ascii=False),flush=True)
                self.robot.trace = []

        def power_off(self):
            self.transition = True
            try: self.robot.power_off()
            finally: self.transition = False

        def emergency_stop(self):
            self.abort.set()
            if not settings.read_only: self.robot.stop()

        def close(self):
            self.abort.set()
            self.stop_frames.set(); self.camera_thread.join(timeout=2)
            self.robot.close()
            rclpy.shutdown(); self.file_lock.close()

    return RosBackend()
