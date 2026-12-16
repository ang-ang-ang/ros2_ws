"""Hardware adapter and a deterministic mock; importing this module needs no ROS."""
from dataclasses import dataclass
from io import BytesIO
import copy
import json
import math
from pathlib import Path
import threading
import time

from robot_smoke.joint_control_core import PARTS, plan_joint, validate_speed
from .waist import WaistPlanner


@dataclass(frozen=True)
class Frame:
    jpeg: bytes
    at: float
    sequence: int


class BaseBackend:
    def __init__(self, settings):
        self.settings = settings
        self.abort = threading.Event()
        self.lease_deadline = 0.0
        self.frames = {}
        self.frame_lock = threading.Lock()
        self.camera_errors = {}
        self.waist = None
        self.waist_error = None
        self.last_lift_report = None

    def waist_state(self, q):
        try:
            if self.waist is None: raise RuntimeError(self.waist_error or '腰腿模型未就绪')
            return self.waist.state(q)
        except Exception as exc:
            return {'available': False, 'error': str(exc), 'active': False}

    def check_abort(self):
        if self.abort.is_set() or time.monotonic() > self.lease_deadline:
            raise RuntimeError('控制已停止或控制租约已失效')

    def frame(self, camera):
        with self.frame_lock:
            return self.frames.get(camera)

    def camera_state(self):
        now = time.monotonic()
        return {key: {
            **info,
            'available': bool(self.frame(key) and now - self.frame(key).at < 2),
            'age_ms': round((now - self.frame(key).at) * 1000) if self.frame(key) else None,
            'error': self.camera_errors.get(key),
        } for key, info in self.settings.cameras.items()}


class MockBackend(BaseBackend):
    """A visibly labelled software simulator. Never imported as a hardware fallback."""
    def __init__(self, settings):
        super().__init__(settings)
        self.lock = threading.RLock()
        self.owned = None
        self.state = 0
        self.mode = 3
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

    def _images(self):
        from PIL import Image, ImageDraw
        seq = 0
        while not self.stop_frames.is_set():
            seq += 1
            for n, key in enumerate(self.settings.cameras):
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
            return dict(ready=True, healthy=True, feedback_age_ms=0, state=self.state,
                        powered_mask=PARTS[self.owned].mask if self.owned else 0,
                        robot_mode=self.mode, profile=1, parts=parts,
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
            self.power_on('b')
            for segment in checks['segments']:
                self.check_abort()
                with self.lock: self.state = 1
                for i in range(1, 21):
                    self.check_abort()
                    with self.lock:
                        self.parts['b']['degrees'] = [a+(b-a)*i/20 for a,b in zip(segment['start_deg'],segment['target_deg'])]
                    time.sleep(.015)
                self.waist.report['motions'].append({'maximum_joint_error_deg': 0., 'measured_lift_m': segment['end_height_m'],
                                                   'endpoint_verified': True, 'phase': 'verified'})
            return {**self.waist.summary(plan, checks), 'measured_lift_cm': height, 'simulated': True}
        finally:
            self.power_off()
            self.waist.last_lift_cm = self.waist.model.fk(self.parts['b']['degrees'])[2][3]*100-self.waist.origin
            self.waist.active = False
            self.last_lift_report = copy.deepcopy(self.waist.report)

    def power_on(self, key):
        self.check_abort()
        with self.lock:
            if self.owned:
                raise RuntimeError('请先下电当前分区')
            p = self.parts[key]
            plan_joint(p['degrees'], p['lower_deg'], p['upper_deg'], 1, '+0')
            self.owned = key; self.mode = PARTS[key].mode

    def move(self, key, axis, delta, speed, max_step):
        self.check_abort()
        validate_speed(speed)
        with self.lock:
            if self.owned != key: raise RuntimeError('请先给所选分区上电')
            p = self.parts[key]; start = p['degrees'].copy()
            target = plan_joint(start, p['lower_deg'], p['upper_deg'], axis, f'{delta:+.10f}', max_step)
            self.state = 1
        try:
            for i in range(1, 21):
                self.check_abort()
                with self.lock: self.parts[key]['degrees'] = [a+(b-a)*i/20 for a,b in zip(start,target)]
                time.sleep(0.015)
        finally:
            with self.lock: self.state = 0
        return {'target_deg': target, 'actual_deg': target, 'simulated': True}

    def power_off(self):
        with self.lock: self.owned = None; self.mode = 3; self.state = 0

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
            super().__init__(readonly=settings.read_only)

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
            return super().healthy()

        def guard(self, *args, **kwargs):
            self.backend.check_abort()
            return super().guard(*args, **kwargs)

        def prepare_body(self, plan):
            self.backend.check_abort()
            self.backend.transition = True
            try: return super().prepare_body(plan)
            finally: self.backend.transition = False

        def power_off(self):
            self.backend.transition = True
            try: return super().power_off()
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
                for key, info in settings.cameras.items():
                    def receive(msg, key=key):
                        with self.image_lock: self.images[key] = (time.monotonic(), msg)
                    self.image_subs.append(self.robot.node.create_subscription(Image, info['topic'], receive, qos_profile_sensor_data))
                self.camera_thread = threading.Thread(target=self._encode_images, daemon=True)
                self.camera_thread.start()
            except BaseException:
                if self.robot: self.robot.close()
                rclpy.shutdown(); self.file_lock.close()
                raise

        @property
        def owned(self):
            return self.robot.owned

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
                healthy, error = True, None
                try:
                    Robot.healthy(robot)  # show hardware health even after a STOP latch
                    if self.owned is not None and not self.transition:
                        part = PARTS[self.owned]
                        if status.powered_mask != part.mask or status.robot_mode != part.mode or status.profile != 1:
                            raise RuntimeError('会话上电分区/模式已被外部更改')
                except Exception as exc: healthy, error = False, str(exc)
                parts = {}
                for key, part in PARTS.items():
                    q = robot.angles(key); lo, hi = self.cached_limits[key]
                    parts[key] = dict(label=part.label, dof=len(q), names=robot.names[key], degrees=q,
                                      lower_deg=lo, upper_deg=hi, out_of_limits=[i+1 for i,(v,a,b) in enumerate(zip(q,lo,hi)) if not a <= v <= b])
                with robot.lock:
                    age = max(time.monotonic()-robot.latest[t][0] for t in ('/inex/system_status','/inex/joint_states','/diagnostics'))
                controller = next(s for s in diagnostic.status if s.name == 'inex_controller')
                return dict(ready=True, healthy=healthy, error=error, feedback_age_ms=round(age*1000),
                            state=status.state, robot_mode=status.robot_mode, powered_mask=status.powered_mask,
                            profile=status.profile, parts=parts, diagnostics=controller.message,
                            cameras=self.camera_state(), waist=self.waist_state(parts['b']['degrees']))
            except Exception as exc:
                return dict(ready=False, healthy=False, error=str(exc), parts={}, cameras=self.camera_state())

        def power_on(self, key):
            self.check_abort()
            self.transition = True
            try: self.robot.power_on(key)
            finally: self.transition = False

        def move(self, key, axis, delta, speed, max_step):
            self.check_abort()
            self.robot.move(key, axis, f'{delta:+.10f}', speed, max_step, motion_timeout=900)
            return {'actual_deg': self.robot.angles(key), 'simulated': False}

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
            try:
                self.robot.lift(plan, self.waist.model, lower, upper, speed, report,
                                segment_timeout=max(90, 90*.01/speed))
                return {**self.waist.summary(plan, checks), 'measured_lift_cm': report['measured_lift_m']*100,
                        'maximum_joint_error_deg': report['maximum_joint_error_deg'], 'simulated': False}
            except Exception as exc:
                report['error'] = str(exc)
                raise
            finally:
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
