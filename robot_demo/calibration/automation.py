"""Reviewed joint sweeps using the existing control service's exclusive lease.

Reading/preview never acquires a lease. Only start() can energize hardware.
No ROS motion clients are created here. All coordinates are measured degrees.
"""
import asyncio
import copy
import math
import secrets
import time
from typing import Literal
from uuid import uuid4

import cv2
import httpx
import numpy as np
from pydantic import BaseModel, ConfigDict, Field, model_validator

from .core import Board, detect, motion_diversity, stationary_joint_sample
from .engine import Capture, atomic
from .sources import CAMERAS

MOUNTS = {'head': ('head', 'h'), 'wrist_a': ('right', 'r'), 'wrist_b': ('left', 'l')}
TERMINAL = {'completed', 'needs_review', 'failed', 'cancelled'}


class Sweep(BaseModel):
    model_config = ConfigDict(extra='forbid', allow_inf_nan=False)
    axes: list[int] = Field(min_length=2, max_length=3)
    strategy: Literal['fixed','adaptive']='fixed'
    grid_size: Literal[3,4]=3
    amplitude_deg: float = Field(default=12, ge=2, le=45)
    step_deg: float = Field(default=2, ge=.5, le=5)
    speed_scale: float = Field(default=.01, ge=.005, le=.05)
    training: int = Field(default=24, ge=12, le=48)
    validation: int = Field(default=6, ge=3, le=12)
    settle_seconds: float = Field(default=.8, ge=.4, le=3)
    action: Literal['fit_intrinsics', 'validate_intrinsics', 'handeye'] = 'handeye'
    method: Literal['park', 'tsai', 'horaud'] = 'park'
    reverse: bool = False
    return_to_start: bool = True

    @model_validator(mode='after')
    def unique_axes(self):
        if len(set(self.axes)) != len(self.axes) or any(type(i) is not int for i in self.axes):
            raise ValueError('请选择 2～3 个不同关节轴')
        if self.strategy=='fixed' and self.amplitude_deg>20:raise ValueError('固定扫描幅度不能超过 20°')
        return self


class Interrupted(RuntimeError):
    pass


def align_origin(previous, corners, image_size):
    """Track ordering through bounded steps, refusing ambiguous/large image jumps."""
    a = np.asarray(previous); b = np.asarray(corners)
    errors = [float(np.sqrt(np.mean(np.sum((a-p)**2, axis=1)))) for p in (b, b[::-1])]
    diagonal = float(np.linalg.norm(image_size))
    index = int(np.argmin(errors))
    if min(errors) > .18*diagonal or abs(errors[0]-errors[1]) < .03*diagonal:
        raise ValueError('棋盘角点跟踪跳变或原点有歧义，已停止；请核对原点后重新预览')
    return (b[::-1].copy() if index else b.copy()), bool(index)


def state_ready(state, backend, *, idle=False):
    if state.get('backend') != backend:
        raise ValueError('控制服务与标定数据后端不一致，禁止混用真机和模拟')
    if not state.get('ready') or not state.get('healthy') or state.get('feedback_age_ms', 1e9) > 400:
        raise ValueError('控制服务反馈未就绪、过期或存在故障')
    control = state.get('control', {})
    if control.get('read_only'):
        raise ValueError('控制服务处于只读模式')
    if idle and (state.get('powered_mask') or control.get('leased') or control.get('busy') or control.get('stopping')):
        raise ValueError('请先释放原控制页控制权并下电；自动流程需要独占控制')


def build_trajectory(state, camera, spec, model=None, measured=None):
    """Check every actual single-axis intermediate target; never clip a bad plan."""
    mount, part = MOUNTS[camera]
    allowed = {1, 2, 3} if camera == 'head' else {5, 6, 7}
    if not set(spec.axes) <= allowed:
        raise ValueError('头部仅支持 J1～J3；腕部自动采集仅支持对应手臂 J5～J7')
    item = state['parts'][part]
    q = np.asarray(item['degrees'], dtype=float)
    lo = np.asarray(item['lower_deg'], dtype=float); hi = np.asarray(item['upper_deg'], dtype=float)
    if len(q) != (3 if camera == 'head' else 7) or not np.isfinite([q, lo, hi]).all():
        raise ValueError('分区关节反馈/限位无效')
    if np.any(q < lo) or np.any(q > hi):
        raise ValueError('当前分区有超限反馈，禁止自动回限位')
    selected = np.asarray(spec.axes)-1
    safe_amplitudes = np.minimum(q[selected]-(lo[selected]+1), (hi[selected]-1)-q[selected])
    violations = []
    for axis, available in zip(spec.axes, safe_amplitudes):
        if spec.amplitude_deg > available:
            i = axis-1
            violations.append(
                f'J{axis} 当前 {q[i]:.3f}°，请求范围 '
                f'[{q[i]-spec.amplitude_deg:.3f}, {q[i]+spec.amplitude_deg:.3f}]°，'
                f'保留余量后允许 [{lo[i]+1:.3f}, {hi[i]-1:.3f}]°')
    if violations:
        available = max(0., float(np.min(safe_amplitudes)))
        # Round down so the displayed suggestion cannot exceed the checked bound.
        suggested = math.floor(available*100)/100
        advice = (f'请把幅度设为不超过 ±{suggested:.2f}° 后重新生成预览'
                  if suggested >= 2 else '当前姿态可用幅度不足 2°，请先调整起始姿态后重新预览')
        raise ValueError('采样幅度触及软限位的 1° 余量：'+'；'.join(violations)+'。'+advice)
    step = min(spec.step_deg, state['control'].get('max_step_deg', 0))
    if step < .5:
        raise ValueError('控制服务单步上限小于 0.5°，本自动流程不支持；请核实控制配置')
    rng = np.random.default_rng(20261216)
    pool = []
    for role, count in [('train', spec.training), ('validation', spec.validation)]:
        offsets = rng.uniform(-1, 1, (count, len(spec.axes)))
        if role == 'train':
            for j in range(len(spec.axes)):
                offsets[j*2] = 0; offsets[j*2, j] = 1
                offsets[j*2+1] = 0; offsets[j*2+1, j] = -1
        for offset in offsets:
            target = q.copy()
            target[np.array(spec.axes)-1] += offset*spec.amplitude_deg
            if np.any(target < lo+1) or np.any(target > hi-1):
                raise ValueError('采样幅度触及软限位的 1° 余量，请减小幅度或先调整起始姿态')
            pool.append({'role': role, 'target_deg': target.tolist()})
    # Visit nearby poses, interleaving independent holdout poses with training poses.
    poses = []; current = q.copy()
    while pool:
        i = int(np.argmin([np.sum(abs(np.array(p['target_deg'])-current)) for p in pool]))
        selected = pool.pop(i); poses.append(selected); current = np.array(selected['target_deg'])
    if spec.return_to_start: poses.append({'role': None, 'target_deg': q.tolist()})
    current = q.copy(); steps = []; ranges = []
    baseline = None
    if model:
        if measured is None: raise ValueError('缺少图像时间对应实际关节，无法检查完整 FK')
        baseline, _ = model.fk(measured, mount)
    for index, target in enumerate(poses):
        goal = np.array(target['target_deg'])
        for axis in spec.axes:
            diff = goal[axis-1]-current[axis-1]
            n = math.ceil(abs(diff)/step)
            for _ in range(n):
                delta = float(np.clip(goal[axis-1]-current[axis-1], -step, step))
                current[axis-1] += delta
                xyz = None
                if model:
                    positions = dict(measured)
                    for name, value in zip(item['names'], current): positions[name] = math.radians(value)
                    T, _ = model.fk(positions, mount)
                    distance = np.linalg.norm(T[:3, 3]-baseline[:3, 3])
                    if distance > (.06 if camera == 'head' else .12):
                        raise ValueError('完整 FK 的安装参考位移超出本版范围（头部 6 cm、腕部 12 cm）')
                    xyz = T[:3, 3].tolist(); ranges.append(xyz)
                steps.append({'axis': axis, 'delta_deg': delta, 'target_deg': current.tolist(),
                              'pose_index': index, 'mount_xyz_m': xyz})
                if len(steps)>3000:raise ValueError('预览超过 3000 个单步，请减少采样数量或幅度')
        target['last_step'] = len(steps)-1
        target['index'] = index
    diversity = None
    if model:
        samples = []
        for p in poses:
            if p['role']!='train': continue
            positions = dict(measured)
            for name, value in zip(item['names'], p['target_deg']): positions[name] = math.radians(value)
            T, _ = model.fk(positions, mount); samples.append({'B_T_G':T.tolist()})
        diversity = motion_diversity(samples)
        if spec.action=='handeye' and not diversity['sufficient']:
            raise ValueError('预览的多轴旋转激励不足，不能做手眼标定；请调整轴组合或幅度后重新预览')
    return {'part': part, 'mount': mount, 'origin_deg': q.tolist(), 'poses': poses, 'steps': steps,
            'effective_step_deg': step, 'command_count': len(steps), 'sample_count': spec.training+spec.validation,
            'mount_bounds_m': {'min': np.min(ranges, axis=0).tolist(), 'max': np.max(ranges, axis=0).tolist()} if ranges else None,
            'rotation_diversity': diversity,
            'checks': '全分区软限位、逐轴中间目标、完整 FK 位移；未检查环境障碍物或自碰撞，需人工审阅轨迹与工作空间'}


class ControlClient:
    def __init__(self, token, url='http://127.0.0.1:8000', client=None):
        self.http = client or httpx.AsyncClient(base_url=url, headers={'Authorization': 'Bearer '+token}, timeout=4)
        self.lease = None

    async def call(self, method, path, body=None):
        headers = {'X-Control-Lease': self.lease} if self.lease else {}
        try:
            response = await self.http.request(method, path, json=body, headers=headers)
            data = response.json()
        except (httpx.HTTPError, ValueError) as exc:
            raise RuntimeError('机器人控制服务连接失败') from exc
        if not response.is_success: raise RuntimeError(str(data.get('detail', '控制请求失败')))
        return data

    async def snapshot(self): return await self.call('GET', '/api/state')
    async def acquire(self):
        data = await self.call('POST', '/api/control/lease', {'owner': '自动相机标定'})
        self.lease = data['id']
    async def renew(self): await self.call('POST', '/api/control/heartbeat')
    async def command(self, kind, body, guard):
        guard()
        job = await self.call('POST', '/api/control/'+kind, body)
        deadline = time.monotonic()+120
        while True:
            guard()
            item = await self.call('GET', '/api/jobs/'+job['id'])
            if item['status'] == 'succeeded': return item.get('result')
            if item['status'] == 'failed': raise RuntimeError(item['error'] or '运动失败')
            if time.monotonic() > deadline: raise RuntimeError('自动流程单步动作超时')
            await asyncio.sleep(.1)
    async def release(self):
        if not self.lease: return
        # DELETE is atomically scoped to our lease. Never issue a global STOP that
        # could stop a new owner after our lease has expired.
        try: await self.call('DELETE', '/api/control/lease')
        finally: self.lease = None
    async def close(self): await self.http.aclose()


class MockMotion:
    """Workflow simulator; image/pose pairs remain explicitly synthetic."""
    def __init__(self, source):
        self.source = source; self.lease = None; self.power = None
        self.parts = {key: {'degrees': [0.]*dof, 'lower_deg': [-170.]*dof, 'upper_deg': [170.]*dof,
                            'names': [prefix+'_'+str(i+1) for i in range(dof)]}
                      for key, prefix, dof in [('h', 'head', 3), ('r', 'right', 7), ('l', 'left', 7)]}
    async def snapshot(self):
        return {'backend': 'mock', 'ready': True, 'healthy': True, 'feedback_age_ms': 0,
                'powered_mask': int(self.power is not None), 'parts': copy.deepcopy(self.parts),
                'control': {'max_step_deg': 10, 'leased': self.lease is not None, 'busy': False, 'stopping': False}}
    async def acquire(self):
        if self.lease: raise RuntimeError('模拟控制已被占用')
        self.lease = 'mock'
    async def renew(self):
        if not self.lease: raise RuntimeError('模拟租约失效')
    async def command(self, kind, body, guard):
        guard()
        if not self.lease: raise RuntimeError('模拟租约失效')
        if kind == 'power-on': self.power = body['part']
        elif kind == 'jog':
            if self.power != body['part']: raise RuntimeError('模拟分区未上电')
            await asyncio.sleep(.002); guard()
            self.parts[body['part']]['degrees'][body['axis']-1] += body['delta_deg']
            if getattr(self.source,'adaptive_scene',None):
                from .adaptive import synthetic_mount
                self.source.update_adaptive_mount(synthetic_mount(self.parts[body['part']]['degrees']))
        elif kind == 'power-off': self.power = None
    async def release(self): self.power = None; self.lease = None
    async def close(self): pass


class Automation:
    def __init__(self, engine, token, control_url='http://127.0.0.1:8000', motion=None):
        self.engine = engine; self.source = engine.source
        self.motion = motion or (MockMotion(self.source) if self.source.backend == 'mock' else ControlClient(token, control_url))
        self.plans = {}; self.run = None; self.task = None
        self.browser_secret = None; self.browser_deadline = 0; self.cancelled = asyncio.Event()
        self.start_lock = asyncio.Lock(); self.reason = None
        records = sorted(engine.directory.glob('*/automation_*.json'),key=lambda p:p.stat().st_mtime)
        if records:
            import json
            try:
                old = json.loads(records[-1].read_text())
                if old['status'] not in TERMINAL:
                    old.update(status='cancelled',finished=time.time(),error='服务重启，中断原自动任务；控制服务租约失效后停止，不恢复运动')
                    atomic(records[-1],old)
                self.run = old
            except (OSError,ValueError,KeyError): pass

    @property
    def running(self): return bool(self.task and not self.task.done()) or (self.run is not None and self.run['status'] not in TERMINAL)

    def status(self):
        return {'running': self.running, 'run': copy.deepcopy(self.run),
                'strategies':['fixed','adaptive'],'max_speed_scale':.05,
                'supported': ['head', 'wrist_a', 'wrist_b'], 'default_axes': {'head': [1,2,3], 'wrist_a': [5,6,7], 'wrist_b': [5,6,7]}}

    def guard(self):
        if self.cancelled.is_set(): raise Interrupted(self.reason or '用户停止自动标定')
        if time.monotonic() > self.browser_deadline: raise Interrupted('标定页心跳超时，停止并释放控制')
        if self.run and time.time()-self.run['created'] > 3600: raise Interrupted('自动流程超过 60 分钟，停止')

    async def visual(self, session, previous=None,frame=None):
        frame = frame if frame is not None else await asyncio.to_thread(self.source.frame, session['config']['camera'], Board.model_validate(session['config']['board']))
        corners, quality = await asyncio.to_thread(detect, frame.image, Board.model_validate(session['config']['board']))
        if corners is None or quality['blur_score'] < 30 or quality['area_fraction'] < .008:
            raise ValueError('完整棋盘丢失或图像质量不足，停止剩余轨迹；已采样本保留')
        if np.any(corners < 3) or np.any(corners[:,0] > frame.image.shape[1]-4) or np.any(corners[:,1] > frame.image.shape[0]-4):
            raise ValueError('棋盘角点过于接近画面边缘，请重新摆放棋盘后预览')
        if previous is None: return frame, corners, False
        aligned, reverse = align_origin(previous, corners, (frame.image.shape[1], frame.image.shape[0]))
        return frame, aligned, reverse

    async def preview(self, ident, spec):
        if self.running: raise ValueError('自动流程正在执行')
        s = self.engine.detail(ident)
        if s['backend'] != self.source.backend or s['config']['mode'] == 'depth': raise ValueError('自动采集只支持同后端的彩色内参/安装外参会话')
        if s['samples']: raise ValueError('自动流程请新建空会话，避免混用棋盘原点和历史样本')
        expected_mode = 'handeye' if spec.action == 'handeye' else 'intrinsics'
        if s['config']['mode'] != expected_mode: raise ValueError('自动求解类型与会话不匹配')
        mount, _ = MOUNTS[s['config']['camera']]
        if expected_mode == 'handeye' and s['config']['mount'] != mount:
            raise ValueError('相机/法兰不一致：头部=head，A=右腕，B=左腕；请新建正确会话')
        if self.engine.model and s['robot_model_sha256'] != self.engine.model.sha256:
            raise ValueError('机器人模型已变化，请新建会话')
        state = await self.motion.snapshot(); state_ready(state, self.source.backend, idle=True)
        frame, corners, _ = await self.visual(s)
        joint, sync = stationary_joint_sample(self.source.joints(), frame.stamp)
        if not self.engine._same_camera(s['camera_info'], frame.info): raise ValueError('相机信息已变化，请新建会话')
        if spec.strategy=='adaptive':
            from .adaptive import prepare
            if spec.reverse:corners=corners[::-1].copy()
            trajectory=await asyncio.to_thread(prepare,self.engine,s,state,joint['positions'],frame,corners,spec)
        else:trajectory = build_trajectory(state, s['config']['camera'], spec, self.engine.model, joint['positions'])
        for key, p in state['parts'].items():
            if key not in ('h','r','l','b'): continue
            prefix = {'h':'head','r':'right','l':'left','b':'body'}[key]
            if self.source.backend == 'ros' and max(abs(math.degrees(joint['positions'][prefix+'_'+str(i+1)])-value) for i,value in enumerate(p['degrees'])) > .3:
                raise ValueError('控制服务与图像匹配反馈不一致，请等停稳后重新预览')
        if spec.reverse and spec.strategy=='fixed': corners = corners[::-1].copy()
        plan = {'id': uuid4().hex, 'session_id': ident, 'revision': s['revision'], 'created': time.time(),
                'expires': time.time()+300, 'backend': self.source.backend, 'camera': s['config']['camera'],
                'spec': spec.model_dump(), 'trajectory': trajectory, 'initial_corners': corners.tolist(),
                'all_origin_deg': {k:p['degrees'] for k,p in state['parts'].items()},
                'synchronization': sync, 'model_sha256': s['robot_model_sha256']}
        self.plans[plan['id']] = plan
        while len(self.plans)>8: self.plans.pop(next(iter(self.plans)))
        return copy.deepcopy(plan)

    async def start(self, plan_id, confirmed):
        async with self.start_lock:
            if self.running: raise ValueError('已有自动任务执行中')
            if not confirmed: raise ValueError('请确认已审阅具体轨迹，棋盘/底盘固定且工作空间清空、现场可急停')
            if plan_id not in self.plans: raise ValueError('预览不存在，请先生成轨迹')
            plan = self.plans[plan_id]
            if time.time()>plan['expires']: raise ValueError('预览已超过 5 分钟，请重新预览')
            s = self.engine.detail(plan['session_id'])
            if s['revision'] != plan['revision']: raise ValueError('会话已变化，请重新预览')
            if self.engine.active_job and self.engine.job(self.engine.active_job)['status'] == 'running': raise ValueError('请先等待当前求解结束')
            state = await self.motion.snapshot(); state_ready(state, self.source.backend, idle=True)
            self._check_positions(state, plan['all_origin_deg'])
            if self.engine.model and plan['model_sha256']!=self.engine.model.sha256:raise ValueError('预览后机器人模型变化，请重新预览')
            frame, aligned, _ = await self.visual(s, plan['initial_corners'])
            if not self.engine._same_camera(s['camera_info'],frame.info):raise ValueError('相机参数已变化，请新建会话')
            if np.sqrt(np.mean(np.sum((aligned-np.array(plan['initial_corners']))**2,axis=1)))>3:
                raise ValueError('预览后棋盘/相机图像已变化，请固定棋盘后重新预览')
            stationary_joint_sample(self.source.joints(), frame.stamp)
            self.cancelled.clear(); self.reason = None
            self.browser_secret = secrets.token_urlsafe(24); self.browser_deadline = time.monotonic()+6
            self.run = {'id':uuid4().hex, 'session_id':s['id'], 'status':'starting', 'stage':'等待接管',
                        'created':time.time(), 'finished':None, 'plan':copy.deepcopy(plan),
                        'pose_index':0, 'steps_done':0, 'samples_done':0, 'events':[], 'error':None, 'solve_job':None}
            try:atomic(self.engine.directory/s['id']/('automation_'+self.run['id']+'.json'),self.run)
            except OSError as exc:
                self.run=None;self.browser_secret=None
                raise ValueError('自动流程记录无法保存，未启动运动') from exc
            self.engine.automation_session = s['id']
            self.task = asyncio.create_task(self._execute(copy.deepcopy(s), copy.deepcopy(plan)))
            return {'run':copy.deepcopy(self.run), 'heartbeat_token':self.browser_secret}

    @staticmethod
    def _check_positions(state, expected, tolerance=.3):
        for key, values in expected.items():
            current = state.get('parts',{}).get(key,{}).get('degrees',[])
            if len(values)!=len(current) or max(abs(a-b) for a,b in zip(values,current))>tolerance:
                raise ValueError('实际姿态偏离已预览轨迹，请重新生成预览')

    def heartbeat(self, token):
        if not secrets.compare_digest(token, self.browser_secret or '') or not self.run: raise ValueError('自动任务心跳无效')
        if not self.running:return self.status()
        if time.monotonic()>self.browser_deadline: raise ValueError('心跳已超时，不能恢复旧任务')
        self.browser_deadline = time.monotonic()+6
        return self.status()

    def event(self, text, **data):
        self.run['stage'] = text
        self.run['events'].append({'time':time.time(), 'message':text, **data})
        if len(self.run['events'])>2000: self.run['events'].pop(0)

    async def _watch(self):
        try:
            while True:
                self.guard()
                await self.motion.renew()
                await asyncio.sleep(.7)
        except asyncio.CancelledError: raise
        except Exception as exc:
            self.reason = str(exc); self.cancelled.set()
            try: await self.motion.release()
            except Exception as cleanup: self.event('控制释放异常，等待控制服务租约到期', error=str(cleanup))

    async def _pause(self, seconds):
        deadline = time.monotonic()+seconds
        while time.monotonic()<deadline:
            self.guard(); await asyncio.sleep(min(.1, max(0,deadline-time.monotonic())))

    async def _wait_positions(self, expected):
        deadline = time.monotonic()+3
        while True:
            self.guard(); state = await self.motion.snapshot(); state_ready(state, self.source.backend)
            try:
                self._check_positions(state, expected, .3)
                return state
            except ValueError:
                if time.monotonic()>deadline: raise
            await asyncio.sleep(.1)

    async def _execute(self, session, plan):
        if plan['spec'].get('strategy')=='adaptive':
            from .adaptive import execute
            return await execute(self,session,plan)
        watch = None; acquired = False
        spec = Sweep.model_validate(plan['spec']); trajectory = plan['trajectory']; expected = copy.deepcopy(plan['all_origin_deg'])
        previous = plan['initial_corners']; step_index = 0
        try:
            self.guard(); await self.motion.acquire(); acquired = True
            self.guard(); state = await self.motion.snapshot(); state_ready(state, self.source.backend)
            self._check_positions(state, expected)
            watch = asyncio.create_task(self._watch())
            self.run['status'] = 'running'; self.event('分区上电', part=trajectory['part'])
            await self.motion.command('power-on', {'part':trajectory['part']}, self.guard)
            for p in trajectory['poses']:
                self.guard(); self.run['pose_index'] = p['index']+1
                returning = p['role'] is None
                self.event('返回起始姿态' if returning else '移动到采样姿态', pose_index=p['index']+1, role=p['role'])
                while step_index <= p['last_step']:
                    self.guard(); step = trajectory['steps'][step_index]
                    state = await self.motion.snapshot(); state_ready(state, self.source.backend)
                    self._check_positions(state, expected, .35)
                    axis = step['axis']; part = trajectory['part']
                    actual = state['parts'][part]['degrees'][axis-1]
                    delta = step['target_deg'][axis-1]-actual
                    if abs(delta)>trajectory['effective_step_deg']+.35: raise ValueError('单步实际增量超出预览边界')
                    delta = float(np.clip(delta,-trajectory['effective_step_deg'],trajectory['effective_step_deg']))
                    if abs(delta)>.03:
                        await self.motion.command('jog', {'part':part,'axis':axis,'delta_deg':delta,'speed_scale':spec.speed_scale}, self.guard)
                    expected[part] = step['target_deg']
                    measured_state = await self._wait_positions(expected)
                    actual_deg = measured_state['parts'][part]['degrees']
                    self.event('单步实际到位',axis=axis,requested_delta_deg=delta,target_deg=step['target_deg'],
                               measured_deg=actual_deg,maximum_joint_error_deg=max(abs(a-b) for a,b in zip(actual_deg,step['target_deg'])))
                    self.run['steps_done'] = step_index+1; step_index += 1
                    # Every bounded intermediate move must keep the board visible.
                    if self.source.backend == 'ros':
                        await self._pause(.12)
                        _, previous, _ = await self.visual(session, previous)
                if returning: continue
                self.event('等待停稳并采集', pose_index=p['index']+1)
                ready_since = time.monotonic()
                await self._pause(spec.settle_seconds)
                if self.source.backend == 'mock': self.source.advance()
                frame, aligned, reverse = await self.visual(session, previous if self.source.backend=='ros' else None)
                if self.source.backend == 'ros':
                    if frame.received < ready_since: raise ValueError('采样图像早于本次停稳窗口，请检查相机延迟')
                    joint, _ = stationary_joint_sample(self.source.joints(), frame.stamp)
                    for key, values in expected.items():
                        prefix = {'h':'head','r':'right','l':'left','b':'body'}[key]
                        if max(abs(math.degrees(joint['positions'][prefix+'_'+str(i+1)])-value) for i,value in enumerate(values))>.3:
                            raise ValueError('图像对应反馈未到本次目标位置，拒绝采样')
                elif spec.reverse: reverse=True; aligned=aligned[::-1].copy()
                self.guard()
                saved = await asyncio.to_thread(self.engine.capture, session['id'], Capture(role=p['role'], reverse=reverse), True, frame)
                previous = aligned
                self.run['samples_done'] = len(saved['samples'])
                self.event('原图与反馈已保存', sample_id=saved['samples'][-1]['id'], role=p['role'])
            self.guard(); self.event('采集完成，分区下电')
            await self.motion.command('power-off', None, self.guard)
            if watch:
                watch.cancel(); await asyncio.gather(watch, return_exceptions=True); watch = None
            await self.motion.release(); acquired = False
            self.guard(); self.run['status'] = 'solving'; self.event('自动求解与独立验证')
            job = self.engine.submit(session['id'], spec.action, spec.method, automation=True)
            self.run['solve_job'] = job['id']
            while True:
                self.guard(); job = self.engine.job(job['id'])
                if job['status'] != 'running': break
                await asyncio.sleep(.2)
            if job['status'] == 'failed': raise ValueError(job['error'])
            self.run['status'] = 'completed' if job['result']['status']=='candidate_pass' else 'needs_review'
            self.event('候选参数通过初筛' if self.run['status']=='completed' else '采集和求解完成，指标需要检查或补采')
        except Interrupted as exc:
            self.run['status'] = 'cancelled'; self.run['error'] = str(exc); self.event(str(exc))
        except Exception as exc:
            self.run['status'] = 'cancelled' if self.cancelled.is_set() else 'failed'
            self.run['error'] = self.reason or str(exc); self.event(self.run['error'])
        finally:
            if watch:
                watch.cancel(); await asyncio.gather(watch, return_exceptions=True)
            if acquired or self.motion.lease:
                try: await self.motion.release()
                except Exception as exc:
                    self.run['status'] = 'failed'; self.run['error'] = (self.run['error'] or '')+'；释放控制异常：'+str(exc)
            self.engine.automation_session = None
            self.run['finished'] = time.time()
            try: atomic(self.engine.directory/session['id']/('automation_'+self.run['id']+'.json'), self.run)
            except OSError as exc:
                self.run['status'] = 'failed'; self.run['error'] = '自动流程记录保存失败：'+str(exc)

    async def stop(self, reason='用户停止自动标定'):
        if not self.running: return self.status()
        self.reason = reason; self.cancelled.set(); self.run['status'] = 'stopping'
        try: await self.motion.release()
        except Exception as exc: self.event('停止清理异常，等待控制服务租约到期', error=str(exc))
        return self.status()

    async def close(self):
        if self.running: await self.stop('标定服务关闭')
        if self.task: await self.task
        await self.motion.close()
