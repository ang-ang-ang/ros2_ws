"""One controller lease, no motion queue, cancellation independent of the job lock."""
import asyncio
import copy
import secrets
import time
from uuid import uuid4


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

    async def start(self):
        self.latest = await asyncio.to_thread(self.backend.snapshot)
        self.monitor = asyncio.create_task(self._monitor())

    async def _monitor(self):
        while True:
            try:
                self.latest = await asyncio.to_thread(self.backend.snapshot)
                self.sequence += 1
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
            'busy': self.busy, 'stopping': self.stopping,
            'read_only': self.settings.read_only,
            'max_step_deg': self.settings.max_step_deg,
            'last_error': self.last_error,
        }
        return result

    def acquire(self, owner):
        if self.settings.read_only: raise ControlError(403, '服务器以只读模式运行')
        if self.lease or self.busy or self.stopping or self.backend.owned is not None:
            raise ControlError(409, '控制权已被占用或正在停止清理')
        if not self.latest.get('ready') or not self.latest.get('healthy'):
            raise ControlError(503, '机器人反馈未就绪')
        if self.latest.get('powered_mask', 0) != 0:
            raise ControlError(409, '已有外部分区上电，请先由原控制端释放')
        self.lease = {'id': secrets.token_urlsafe(24), 'owner': owner}
        self.deadline = time.monotonic() + self.settings.lease_seconds
        self.backend.lease_deadline = self.deadline
        self.last_error = None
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
        if kind == 'lift' and (self.backend.owned is not None or self.backend.snapshot().get('powered_mask', 0)):
            raise ControlError(409, '整体抬升前请先下电所有分区；抬升会自动对躯干上电并在完成后下电')
        if kind == 'endpoint':
            try: plan = self.backend.endpoint.validate(arguments['plan_id'])
            except (ValueError, RuntimeError) as exc: raise ControlError(422,str(exc)) from exc
            if self.backend.owned != plan['part']: raise ControlError(409,'请先给预览对应的手臂上电')
        job = {'id': str(uuid4()), 'kind': kind, 'arguments': arguments, 'status': 'queued',
               'created_at': time.time(), 'finished_at': None, 'result': None, 'error': None}
        # Bound history; never discard the running command.
        while len(self.jobs) >= 64:
            self.jobs.pop(next(iter(self.jobs)))
        self.jobs[job['id']] = job
        self.busy = True
        self.backend.abort.clear()
        self.active = asyncio.create_task(self._execute(job))
        return copy.deepcopy(job)

    async def _execute(self, job):
        job['status'] = 'running'
        try:
            kind, args = job['kind'], job['arguments']
            if kind == 'power_on':
                await asyncio.to_thread(self.backend.power_on, args['part'])
            elif kind == 'power_off':
                await asyncio.to_thread(self.backend.power_off)
            elif kind == 'jog':
                job['result'] = await asyncio.to_thread(self.backend.move, args['part'], args['axis'], args['delta'], args['speed'], self.settings.max_step_deg)
            elif kind == 'lift':
                job['result'] = await asyncio.to_thread(self.backend.lift, args['height'], args['speed'])
            elif kind == 'endpoint':
                job['result'] = await asyncio.to_thread(self.backend.move_endpoint,args['plan_id'],args['speed'])
            # A STOP arriving at completion must not be reported as an ordinary success.
            if self.backend.abort.is_set(): raise RuntimeError('命令已中止')
            job['status'] = 'succeeded'
        except Exception as exc:
            job['status'] = 'failed'; job['error'] = str(exc)
            if job['kind'] == 'lift':
                job['result'] = copy.deepcopy(self.backend.last_lift_report)
            if job['kind'] == 'endpoint':
                job['result'] = copy.deepcopy(self.backend.last_endpoint_report)
            self.last_error = str(exc)
            self.backend.abort.set()
            self.lease = None
            self.backend.lease_deadline = 0
            try:
                await asyncio.to_thread(self.backend.power_off)
            except Exception as cleanup:
                job['error'] += '; 下电清理异常：' + str(cleanup)
                self.last_error = job['error']
        finally:
            job['finished_at'] = time.time()
            self.busy = False

    def stop(self, reason='用户停止'):
        self.backend.abort.set()
        self.lease = None
        self.backend.lease_deadline = 0
        if not self.stopping:
            self.stopping = True
            self.stop_task = asyncio.create_task(self._stop_and_cleanup(reason, self.active))
        return {'accepted': True, 'message': '已请求停止并下电本服务分区', 'reason': reason}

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
            self.stopping = False

    async def close(self):
        self.closed = True
        self.monitor.cancel()
        await asyncio.gather(self.monitor, return_exceptions=True)
        if self.backend.owned is not None or self.busy:
            self.stop('服务关闭')
        if self.stop_task: await self.stop_task
        await asyncio.to_thread(self.backend.close)
