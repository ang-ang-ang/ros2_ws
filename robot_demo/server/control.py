"""One controller lease, no motion queue, cancellation independent of the job lock."""
import asyncio
import copy
import secrets
import time
from uuid import uuid4

from robot_smoke.joint_control_core import PARTS, plan_joint
from .events import EventLog


class ControlError(Exception):
    def __init__(self, status, message):
        self.status, self.message = status, message
        super().__init__(message)


class Controller:
    def __init__(self, backend, settings):
        self.backend, self.settings = backend, settings
        self.lease = None
        self.deadline = 0.0
        self.busy = False
        self.stopping = False
        self.jobs = {}
        self.active = None
        self.stop_task = None
        self.last_error = None
        self.latest = {}
        self.sequence = 0
        self.closed = False
        self.events = EventLog()
        self.backend.emit = self.events.add
        self._waist_progress = None

    async def start(self):
        self.latest = await asyncio.to_thread(self.backend.snapshot)
        self.monitor = asyncio.create_task(self._monitor())
        self.events.add('INFO','system','控制服务已启动',backend=self.settings.backend,read_only=self.settings.read_only)

    async def _monitor(self):
        while True:
            try:
                self.latest = await asyncio.to_thread(self.backend.snapshot)
                self.sequence += 1
                waist=self.latest.get('waist') or {}
                marker=(waist.get('completed_segments'),waist.get('total_segments')) if waist.get('active') else None
                if marker is not None and marker!=self._waist_progress:
                    self.events.add('INFO','waist','抬升执行进度',completed_segments=marker[0],segments=marker[1],height_cm=waist.get('current_lift_cm'))
                self._waist_progress=marker
                expired = self.lease is not None and time.monotonic() >= self.deadline
                bad_feedback = self.backend.owned is not None and not self.latest.get('healthy')
                if (expired or bad_feedback) and not self.stopping:
                    self.stop('控制租约超时' if expired else '机器人反馈异常')
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                self.latest = {'ready': False, 'healthy': False, 'parts': {}, 'error': str(exc)}
                if self.backend.owned is not None and not self.stopping:
                    self.stop('状态读取失败')
            await asyncio.sleep(1 / self.settings.state_hz)

    def state(self):
        result = copy.deepcopy(self.latest)
        result.update(type='state', schema_version=1, sequence=self.sequence,
                      timestamp=time.time(), backend=self.settings.backend)
        result['control'] = {
            'leased': self.lease is not None,
            'owner': self.lease['owner'] if self.lease else None,
            'lease_expires_in': max(0, self.deadline-time.monotonic()) if self.lease else 0,
            'owned_part': self.backend.owned,
            'owned_parts': [key for key in PARTS if key in self.backend.owned_parts],
            'owned_powered_mask': sum(PARTS[key].mask for key in self.backend.owned_parts),
            'power_policy': self.backend.power_policy,
            'busy': self.busy, 'stopping': self.stopping,
            'read_only': self.settings.read_only,
            'max_step_deg': self.settings.max_step_deg,
            'last_error': self.last_error,
            'automatic_power': bool(self.lease and self.lease.get('automatic_power')),
        }
        report = self.backend.last_endpoint_report
        result['endpoint_motion'] = ({key: report.get(key) for key in
            ('segment_count', 'completed_segments', 'current_segment', 'phase', 'error')}
            if report is not None else None)
        report = self.backend.last_arm_reset_report
        result['arm_reset_motion'] = ({key: report.get(key) for key in
            ('plan_id', 'segment_count', 'completed_segments', 'current_segment', 'current_part', 'phase', 'error')}
            if report is not None else None)
        return result

    def acquire(self, owner, automatic_power=False, power_policy='switch'):
        if self.settings.read_only: raise ControlError(403, '服务器以只读模式运行')
        if self.lease or self.busy or self.stopping or self.backend.owned is not None:
            raise ControlError(409, '控制权已被占用或正在停止清理')
        if not self.latest.get('ready') or not self.latest.get('healthy'):
            raise ControlError(503, '机器人反馈未就绪')
        if self.latest.get('powered_mask', 0) != 0:
            raise ControlError(409, '已有外部分区上电，请先由原控制端释放')
        if power_policy == 'retain' and not automatic_power:
            raise ControlError(422, '保持上电策略需要 automatic_power=true')
        try: self.backend.configure_power_policy(power_policy)
        except (ValueError, RuntimeError) as exc: raise ControlError(422, str(exc)) from exc
        self.lease = {'id': secrets.token_urlsafe(24), 'owner': owner, 'automatic_power': automatic_power, 'power_policy': power_policy}
        self.deadline = time.monotonic() + self.settings.lease_seconds
        self.backend.lease_deadline = self.deadline
        self.last_error = None
        self.events.add('INFO','control','控制权已接管',owner=owner,automatic_power=automatic_power,power_policy=power_policy)
        return {**self.lease, 'expires_in': self.settings.lease_seconds}

    def check_lease(self, lease_id):
        if self.settings.read_only: raise ControlError(403, '服务器以只读模式运行')
        if not self.lease or not secrets.compare_digest(lease_id or '', self.lease['id']):
            raise ControlError(409, '请先接管控制，或控制权已失效')
        if time.monotonic() >= self.deadline:
            self.stop('控制租约超时')
            raise ControlError(409, '控制租约已过期，请重新接管')

    def renew(self, lease_id):
        self.check_lease(lease_id)
        self.deadline = time.monotonic() + self.settings.lease_seconds
        self.backend.lease_deadline = self.deadline
        return {'expires_in': self.settings.lease_seconds}

    def submit(self, lease_id, kind, **arguments):
        self.check_lease(lease_id)
        if self.busy or self.stopping:
            raise ControlError(409, '已有命令执行中；不排队、不叠加目标')
        if not self.latest.get('healthy'):
            raise ControlError(503, '反馈异常，禁止动作')
        if kind == 'jog' and abs(arguments['delta']) > self.settings.max_step_deg:
            raise ControlError(422, f'单次步长不得超过 {self.settings.max_step_deg:g}°')
        if kind == 'gripper':
            if arguments['side'] not in ('l', 'r'):
                raise ControlError(422, '夹爪仅支持左右（l/r）')
            if not 0 <= arguments['opening'] <= 100:
                raise ControlError(422, '夹爪开口比例必须在 0～100%')
        automatic=bool(self.lease.get('automatic_power'))
        if kind == 'prepare-arms':
            if not automatic or self.backend.power_policy != 'retain':
                raise ControlError(409, '准备双臂需要网页多分区保持上电租约')
            try:
                s = self.backend.snapshot()
                for key in ('l', 'r'):
                    p = s['parts'][key]
                    plan_joint(p['degrees'], p['lower_deg'], p['upper_deg'], 1, '+0')
            except (ValueError, RuntimeError, KeyError) as exc: raise ControlError(422, str(exc)) from exc
        if automatic and kind=='jog':
            # Validate the target BEFORE any partition switch or power request.
            try:
                p=self.backend.snapshot()['parts'][arguments['part']]
                plan_joint(p['degrees'],p['lower_deg'],p['upper_deg'],arguments['axis'],f"{arguments['delta']:+.10f}",self.settings.max_step_deg)
            except (ValueError,RuntimeError,KeyError) as exc:raise ControlError(422,str(exc)) from exc
        if kind == 'lift' and not automatic and (self.backend.owned is not None or self.backend.snapshot().get('powered_mask', 0)):
            raise ControlError(409, '整体抬升前请先下电所有分区；抬升会自动对躯干上电并在完成后下电')
        if kind == 'endpoint':
            try: plan = self.backend.endpoint.validate(arguments['plan_id'])
            except (ValueError, RuntimeError) as exc: raise ControlError(422,str(exc)) from exc
            if not automatic and not self.backend.owns(plan['part']): raise ControlError(409,'请先给预览对应的手臂上电')
        if kind == 'arm-reset':
            if not automatic: raise ControlError(409, '手臂准备位需要按需上电模式，请释放后通过网页重新接管')
            if self.backend.arm_reset is None: raise ControlError(503, self.backend.arm_reset_error or '手臂准备位未就绪')
            try: self.backend.arm_reset.validate(arguments['plan_id'])
            except (ValueError, RuntimeError) as exc: raise ControlError(422, str(exc)) from exc
        job = {'id': str(uuid4()), 'kind': kind, 'arguments': arguments, 'status': 'queued',
               'created_at': time.time(), 'finished_at': None, 'result': None, 'error': None,
               'automatic_power': automatic}
        # Bound history; never discard the running command.
        while len(self.jobs) >= 64:
            self.jobs.pop(next(iter(self.jobs)))
        self.jobs[job['id']] = job
        self.busy = True
        self.backend.abort.clear()
        self.events.add('INFO','control','已接收控制命令',job_id=job['id'],kind=kind,**arguments)
        self.active = asyncio.create_task(self._execute(job))
        return copy.deepcopy(job)

    async def _execute(self, job):
        job['status'] = 'running'
        try:
            kind, args = job['kind'], job['arguments']
            if job['automatic_power'] and kind in ('jog','endpoint','lift'):
                target=(self.backend.endpoint.validate(args['plan_id'])['part'] if kind=='endpoint' else args.get('part'))
                await asyncio.to_thread(self._prepare_partition,target)
            if kind == 'power_on':
                await asyncio.to_thread(self.backend.power_on, args['part'])
            elif kind == 'power_off':
                await asyncio.to_thread(self.backend.power_off)
            elif kind == 'jog':
                job['result'] = await asyncio.to_thread(self.backend.move, args['part'], args['axis'], args['delta'], args['speed'], self.settings.max_step_deg)
            elif kind == 'gripper':
                job['result'] = await asyncio.to_thread(self.backend.gripper_open, args['side'], args['opening'])
            elif kind == 'lift':
                job['result'] = await asyncio.to_thread(self.backend.lift, args['height'], args['speed'])
            elif kind == 'endpoint':
                job['result'] = await asyncio.to_thread(self.backend.move_endpoint,args['plan_id'],args['speed'])
            elif kind == 'arm-reset':
                job['result'] = await asyncio.to_thread(self.backend.arm_reset.execute, args['plan_id'], args['speed'], self._prepare_partition)
            elif kind == 'prepare-arms':
                await asyncio.to_thread(self._prepare_arms)
                job['result'] = {'owned_parts': [key for key in PARTS if key in self.backend.owned_parts],
                                 'powered_mask': self.backend.snapshot()['powered_mask'], 'motion_sent': False}
            # A STOP arriving at completion must not be reported as an ordinary success.
            if self.backend.abort.is_set(): raise RuntimeError('命令已中止')
            job['status'] = 'succeeded'
            self.events.add('INFO','control','控制命令完成',job_id=job['id'],kind=kind,
                            duration_ms=round((time.time()-job['created_at'])*1000))
        except Exception as exc:
            job['status'] = 'failed'; job['error'] = str(exc)
            if job['kind'] == 'lift':
                job['result'] = copy.deepcopy(self.backend.last_lift_report)
            if job['kind'] == 'endpoint':
                job['result'] = copy.deepcopy(self.backend.last_endpoint_report)
            if job['kind'] == 'arm-reset':
                job['result'] = copy.deepcopy(self.backend.last_arm_reset_report)
            self.last_error = str(exc)
            self.events.add('ERROR','control','控制命令失败，停止并下电',job_id=job['id'],kind=job['kind'],error=str(exc))
            self.backend.abort.set()
            self.lease = None
            self.backend.lease_deadline = 0
            try:
                await asyncio.to_thread(self.backend.power_off)
            except Exception as cleanup:
                job['error'] += '; 下电清理异常：' + str(cleanup)
                self.last_error = job['error']
                self.events.add('ERROR','power','下电清理失败',job_id=job['id'],error=str(cleanup))
        finally:
            job['finished_at'] = time.time()
            self.busy = False

    def _prepare_partition(self, target):
        """Prepare owned groups without adopting outside power; retain or switch."""
        self.backend.check_abort()
        state=self.backend.snapshot();owned=self.backend.owned
        expected=sum(PARTS[key].mask for key in self.backend.owned_parts)
        details=dict(part=owned,target_part=target,state=state.get('state'),
                     owned_parts=[p for p in PARTS if p in self.backend.owned_parts],power_policy=self.backend.power_policy,
                     session_phase=state.get('session_phase'),powered_mask=state.get('powered_mask'),
                     expected_powered_mask=expected,robot_mode=state.get('robot_mode'),
                     profile=state.get('profile'),feedback_age_ms=state.get('feedback_age_ms'),
                     feedback_error=state.get('error'))
        self.events.add('DEBUG','power','检查目标分区准备状态',**details)
        def reject(message):
            self.events.add('WARN','power','分区准备检查未通过',error=message,**details)
            raise RuntimeError(message)
        if not state.get('ready') or not state.get('healthy'):
            reject('分区准备前反馈异常：'+str(state.get('error') or '反馈未就绪'))
        if state.get('powered_mask',0)!=expected:
            reject('存在外部分区上电或所有权变化，禁止自动切换')
        # Vendor RobotSystemStatus: 0=IDLE, 1=READY, 2=RUNNING, 3=ERROR.
        # An already powered, stationary partition normally remains READY (1).
        # Requiring IDLE for every jog incorrectly rejected its second command.
        allowed_states=(0,1) if owned is not None else (0,)
        if state.get('state') not in allowed_states or state.get('session_phase')!=0:
            label={0:'IDLE',1:'READY',2:'RUNNING',3:'ERROR'}.get(state.get('state'),'未知')
            reject(f'分区准备前机器人未处于空闲/待命：state={state.get("state")}（{label}），'
                   f'session_phase={state.get("session_phase")}；禁止开始新动作')
        if target is not None and state['parts'][target]['out_of_limits']:
            reject('目标分区反馈超限，禁止自动上电')
        if target is not None and self.backend.owns(target): return
        retaining = self.backend.power_policy == 'retain' and target is not None
        if retaining:
            self.events.add('INFO', 'power', '追加目标分区上电，保留已上电分区', part=target,
                            owned_parts=[p for p in PARTS if p in self.backend.owned_parts])
            self.backend.power_on(target)
            self.backend.check_abort()
            latest = self.backend.snapshot()
            expected = sum(PARTS[key].mask for key in self.backend.owned_parts)
            if not latest.get('healthy') or not self.backend.owns(target) or latest.get('powered_mask') != expected:
                raise RuntimeError('追加上电反馈与会话所有权不匹配')
            return
        if owned is not None:
            self.events.add('INFO','power','清理所有会话分区下电' if self.backend.power_policy=='retain' else '自动切换：原分区下电',part=owned,next_part=target,
                            owned_parts=[p for p in PARTS if p in self.backend.owned_parts])
            self.backend.power_off()
        self.backend.check_abort()
        state=self.backend.snapshot()
        if self.backend.owned is not None or state.get('powered_mask',0):
            raise RuntimeError('未确认原分区全部下电，取消后续动作')
        if target is not None:
            self.events.add('INFO','power','按需给目标分区上电',part=target)
            self.backend.power_on(target)
            self.backend.check_abort()
            state=self.backend.snapshot()
            if self.backend.owned!=target or state.get('powered_mask')!=PARTS[target].mask:
                raise RuntimeError('目标分区上电反馈不匹配')

    def _prepare_arms(self):
        # Validate BOTH before the first write, including a change after submit.
        self.backend.check_abort(); s = self.backend.snapshot()
        for key in ('l', 'r'):
            p = s['parts'][key]
            plan_joint(p['degrees'], p['lower_deg'], p['upper_deg'], 1, '+0')
        for key in ('l', 'r'): self._prepare_partition(key)

    def stop(self, reason='用户停止'):
        self.backend.abort.set()
        self.lease = None
        self.backend.lease_deadline = 0
        if not self.stopping:
            self.events.add('WARN','control','停止并下电请求',reason=reason)
            self.stopping = True
            self.stop_task = asyncio.create_task(self._stop_and_cleanup(reason, self.active))
        return {'accepted': True, 'message': '已请求停止并下电所有会话分区', 'reason': reason}

    async def _stop_and_cleanup(self, reason, active):
        errors = []
        try:
            try: await asyncio.to_thread(self.backend.emergency_stop)
            except Exception as exc: errors.append(str(exc))
            if active and not active.done(): await active
            try: await asyncio.to_thread(self.backend.power_off)
            except Exception as exc: errors.append(str(exc))
        finally:
            self.last_error = '; '.join(errors) if errors else reason
            self.events.add('ERROR' if errors else 'INFO','power','停止清理结束',reason=reason,errors=errors)
            self.stopping = False

    async def close(self):
        self.closed = True
        self.monitor.cancel()
        await asyncio.gather(self.monitor, return_exceptions=True)
        if self.backend.owned is not None or self.busy:
            self.stop('服务关闭')
        if self.stop_task: await self.stop_task
        await asyncio.to_thread(self.backend.close)
