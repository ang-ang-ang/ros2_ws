import asyncio
from contextlib import asynccontextmanager
from pathlib import Path
import secrets
import time
from typing import Annotated, Literal
from urllib.parse import urlsplit

from fastapi import Depends, FastAPI, Header, HTTPException, Query, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, Response, StreamingResponse
from fastapi.exceptions import RequestValidationError
from fastapi.staticfiles import StaticFiles
from fastapi.security import HTTPBearer
from pydantic import BaseModel, ConfigDict, Field

from .backends import MockBackend, create_ros_backend
from .control import Controller, ControlError
from .settings import Settings
from .endpoint import MAX_ENDPOINT_DISTANCE_MM, MAX_ENDPOINT_REQUEST_MM, MAX_PATH_EXCURSION_MM, MAX_ENDPOINT_SEGMENTS

STATIC = Path(__file__).resolve().parent.parent / 'static'
PartKey = Literal['l', 'r', 'b', 'h']
Number = Annotated[float, Field(strict=True, allow_inf_nan=False)]


class Body(BaseModel):
    model_config = ConfigDict(extra='forbid')


class Login(Body):
    token: str = Field(min_length=1, max_length=256)


class Lease(Body):
    owner: str = Field(default='网页控制台', min_length=1, max_length=40)
    automatic_power: bool = Field(default=False,strict=True)
    power_policy: Literal['switch', 'retain'] = 'switch'


class Power(Body):
    part: PartKey


class Jog(Body):
    part: PartKey
    axis: int = Field(strict=True, ge=1, le=7)
    delta_deg: Number = Field(gt=-10.0000001, lt=10.0000001)
    speed_scale: Number = Field(default=0.01, gt=0, le=0.05)


class Gripper(Body):
    part: Literal['gl', 'gr']
    opening: Number = Field(ge=0, le=100)


class Lift(Body):
    height_cm: Number = Field(ge=1, le=30)
    speed_scale: Number = Field(default=0.01, ge=0.001, le=0.02)


Vec3 = tuple[Number, Number, Number]


class PointPick(Body):
    frame_id: str = Field(pattern=r'^[a-f0-9]{32}$')
    u: int = Field(strict=True,ge=0,le=8191)
    v: int = Field(strict=True,ge=0,le=8191)
    space: Literal['color','depth']='color'


class EndpointPreview(Body):
    part: Literal['l','r']
    mode: Literal['absolute','relative']='relative'
    xyz_mm: Vec3
    relative_frame: Literal['base','tool']='base'
    tcp_offset_mm: Vec3=(0.,0.,0.)
    rpy_deg: Vec3 | None=None
    ik_only: bool = Field(default=False,strict=True)


class EndpointMove(Body):
    plan_id: str = Field(pattern=r'^[a-f0-9]{32}$')
    confirmed: bool = Field(strict=True)
    speed_scale: Number = Field(default=.01,ge=.001,le=.02)


class ArmResetPreview(Body):
    selection: Literal['l', 'r', 'both'] = 'both'


def create_app(settings=None, backend_factory=None):
    settings = settings or Settings.from_env()

    @asynccontextmanager
    async def lifespan(app):
        factory = backend_factory or (MockBackend if settings.backend == 'mock' else create_ros_backend)
        backend = await asyncio.to_thread(factory, settings)
        controller = Controller(backend, settings)
        app.state.controller = controller
        await controller.start()
        try: yield
        finally: await controller.close()

    app = FastAPI(title='iNex Robot Control Demo', version='1.2.0', lifespan=lifespan,
                  description='单控制租约、全身关节点动、状态 WebSocket 与三路 MJPEG。角度单位为度。')

    def same_origin(connection):
        origin = connection.headers.get('origin')
        return not origin or urlsplit(origin).netloc == connection.headers.get('host')

    def valid_token(connection):
        auth = connection.headers.get('authorization', '')
        # Cookies are scoped by host, not TCP port. Keep local MOCK and forwarded
        # ROS logins distinct; accept the old name only for existing sessions.
        token = auth[7:] if auth.startswith('Bearer ') else connection.cookies.get(
            'inex_session_'+settings.backend, connection.cookies.get('inex_session', ''))
        return bool(token) and secrets.compare_digest(token.encode(), settings.token.encode())

    bearer = HTTPBearer(auto_error=False)

    async def authorized(request: Request, credential=Depends(bearer)):
        if not same_origin(request): raise HTTPException(403, '不接受跨来源请求')
        if not valid_token(request): raise HTTPException(401, '请输入 API 访问密钥')

    @app.middleware('http')
    async def headers(request, call_next):
        response = await call_next(request)
        response.headers['X-Content-Type-Options'] = 'nosniff'
        response.headers['Referrer-Policy'] = 'no-referrer'
        response.headers['Cache-Control'] = 'no-store'
        response.headers['X-Frame-Options'] = 'DENY'
        return response

    @app.exception_handler(ControlError)
    async def control_error(request, exc):
        app.state.controller.events.add('ERROR' if exc.status>=500 else 'WARN','api',exc.message,path=request.url.path,throttle=2)
        return JSONResponse({'detail': exc.message}, status_code=exc.status)

    @app.exception_handler(RequestValidationError)
    async def validation_error(request, exc):
        # Do not echo raw non-finite JSON numbers (or secrets) in error bodies.
        detail = [{k: item[k] for k in ('loc', 'msg', 'type')} for item in exc.errors()]
        app.state.controller.events.add('WARN','api','请求参数校验失败',path=request.url.path,throttle=2)
        return JSONResponse({'detail': detail}, status_code=422)

    @app.get('/', include_in_schema=False)
    async def index(): return FileResponse(STATIC/'index.html')

    app.mount('/static', StaticFiles(directory=STATIC), name='static')

    @app.get('/healthz')
    async def health():
        return {'ok': True, 'backend': settings.backend, 'robot_ready': app.state.controller.latest.get('ready', False)}

    @app.post('/api/session')
    async def login(body: Login, request: Request):
        if not same_origin(request): raise HTTPException(403, '不接受跨来源请求')
        if not secrets.compare_digest(body.token.encode(), settings.token.encode()): raise HTTPException(401, '访问密钥不正确')
        response = JSONResponse({'authenticated': True})
        response.set_cookie('inex_session_'+settings.backend, settings.token, httponly=True, samesite='strict',
                            secure=request.url.scheme == 'https', max_age=28800)
        return response

    api = [Depends(authorized)]

    @app.get('/api/config', dependencies=api)
    async def config():
        return {'backend': settings.backend, 'read_only': settings.read_only, 'max_step_deg': settings.max_step_deg,
                'max_speed_scale': 0.05, 'state_hz': settings.state_hz, 'camera_hz': settings.camera_hz,
                'min_lift_cm': 1, 'max_lift_cm': 30, 'max_lift_speed_scale': 0.02,
                'lease_seconds': settings.lease_seconds, 'cameras': settings.cameras,
                'web_power_policy':'retain','retained_power_available':True,
                'parallel_ptp_available':False,'motion_execution':'single_action',
                'perception_available':app.state.controller.backend.perception is not None,
                'perception_error':app.state.controller.backend.perception_error,
                'endpoint_available':app.state.controller.backend.endpoint is not None,
                'endpoint_error':app.state.controller.backend.endpoint_error,
                'arm_reset_available':app.state.controller.backend.arm_reset is not None,
                'arm_reset_error':app.state.controller.backend.arm_reset_error,
                'endpoint_max_distance_mm':MAX_ENDPOINT_DISTANCE_MM,'endpoint_max_path_excursion_mm':MAX_PATH_EXCURSION_MM,
                'endpoint_max_request_distance_mm':MAX_ENDPOINT_REQUEST_MM,'endpoint_max_segments':MAX_ENDPOINT_SEGMENTS,
                'endpoint_max_rotation_deg':10,
                'tool_reference':'URDF 法兰原点；link7 → flange 的 110.5 mm 已计入 FK。模型未定义抓取 TCP，偏移默认 0。'}

    @app.get('/api/state', dependencies=api)
    async def state(): return app.state.controller.state()

    @app.get('/api/logs',dependencies=api)
    async def logs(after:int=Query(default=0,ge=0),limit:int=Query(default=200,ge=1,le=300)):
        return app.state.controller.events.read(after,limit)

    @app.post('/api/control/lease', dependencies=api, status_code=201)
    async def acquire(body: Lease): return app.state.controller.acquire(body.owner,body.automatic_power,body.power_policy)

    @app.post('/api/control/prepare-arms', dependencies=api, status_code=202)
    async def prepare_arms(x_control_lease: str | None = Header(default=None)):
        return app.state.controller.submit(x_control_lease, 'prepare-arms')

    @app.post('/api/control/heartbeat', dependencies=api)
    async def heartbeat(x_control_lease: str | None = Header(default=None)):
        return app.state.controller.renew(x_control_lease)

    @app.delete('/api/control/lease', dependencies=api, status_code=202)
    async def release(x_control_lease: str | None = Header(default=None)):
        app.state.controller.check_lease(x_control_lease)
        return app.state.controller.stop('用户释放控制')

    @app.post('/api/control/power-on', dependencies=api, status_code=202)
    async def power_on(body: Power, x_control_lease: str | None = Header(default=None)):
        return app.state.controller.submit(x_control_lease, 'power_on', part=body.part)

    @app.post('/api/control/power-off', dependencies=api, status_code=202)
    async def power_off(x_control_lease: str | None = Header(default=None)):
        return app.state.controller.submit(x_control_lease, 'power_off')

    @app.post('/api/control/jog', dependencies=api, status_code=202)
    async def jog(body: Jog, x_control_lease: str | None = Header(default=None)):
        if body.delta_deg == 0: raise HTTPException(422, '步长不能为零')
        part = app.state.controller.latest.get('parts', {}).get(body.part)
        if not part: raise HTTPException(503, '分区反馈未就绪')
        if body.axis > part['dof']: raise HTTPException(422, '轴号超过该分区有效轴数')
        return app.state.controller.submit(x_control_lease, 'jog', part=body.part, axis=body.axis,
                                           delta=body.delta_deg, speed=body.speed_scale)

    @app.post('/api/control/gripper', dependencies=api, status_code=202)
    async def gripper(body: Gripper, x_control_lease: str | None = Header(default=None)):
        return app.state.controller.submit(x_control_lease, 'gripper', side=body.part[1], opening=body.opening)

    @app.post('/api/control/stop', dependencies=api, status_code=202)
    async def stop(): return app.state.controller.stop()

    preview_lock = asyncio.Lock()

    def feature(name):
        backend=app.state.controller.backend;instance=getattr(backend,name)
        if instance is None:raise HTTPException(503,getattr(backend,name+'_error') or name+' 未就绪')
        return instance

    @app.get('/api/arm-reset/preset', dependencies=api)
    async def arm_reset_preset(): return feature('arm_reset').definition()

    @app.post('/api/arm-reset/preview', dependencies=api)
    async def arm_reset_preview(body: ArmResetPreview):
        controller = app.state.controller
        if controller.busy or controller.stopping or preview_lock.locked(): raise HTTPException(409, '已有动作或规划进行中')
        async with preview_lock:
            controller.events.add('INFO', 'arm_reset', '开始规划手臂准备位', selection=body.selection)
            try:
                plan = await asyncio.to_thread(feature('arm_reset').preview, body.selection)
                controller.events.add('INFO', 'arm_reset', '手臂准备位路径检查通过', plan_id=plan['id'], selection=body.selection, segments=plan['segment_count'])
                return plan
            except (ValueError, RuntimeError) as exc:
                controller.events.add('ERROR', 'arm_reset', '手臂准备位规划失败', error=str(exc))
                raise HTTPException(422, str(exc)) from exc

    @app.post('/api/control/arm-reset', dependencies=api, status_code=202)
    async def arm_reset_move(body: EndpointMove, x_control_lease: str | None = Header(default=None)):
        if not body.confirmed: raise HTTPException(422, '请先审阅准备位路径并确认双臂工作空间')
        feature('arm_reset')
        return app.state.controller.submit(x_control_lease, 'arm-reset', plan_id=body.plan_id, speed=body.speed_scale)

    @app.get('/api/arm-reset/last-report', dependencies=api)
    async def arm_reset_report(): return {'report': app.state.controller.backend.last_arm_reset_report}

    @app.get('/api/perception/head/frame',dependencies=api)
    async def head_frame(depth_view:Literal['native','aligned','aligned_raw']='aligned_raw',
                         depth_range:Literal['auto','1.5','3','5']='3',include_references:bool=True):
        try:return await asyncio.to_thread(feature('perception').capture,depth_view,depth_range,include_references)
        except Exception as exc:raise HTTPException(503,str(exc)) from exc

    @app.post('/api/perception/head/point',dependencies=api)
    async def head_point(body:PointPick):
        try:return await asyncio.to_thread(feature('perception').point,body.frame_id,body.u,body.v,body.space)
        except ValueError as exc:raise HTTPException(422,str(exc)) from exc

    @app.get('/api/endpoint/state',dependencies=api)
    async def endpoint_state(part:Literal['l','r']='l'):
        controller=app.state.controller
        if controller.busy or controller.stopping:raise HTTPException(409,'动作进行中，等待实际到位后读取末端')
        try:return (await asyncio.to_thread(feature('endpoint').measured,part))[2]
        except (ValueError,RuntimeError) as exc:raise HTTPException(503,str(exc)) from exc

    @app.get('/api/gripper/references',dependencies=api)
    async def gripper_reference_definitions():return feature('endpoint').gripper.config

    @app.post('/api/endpoint/preview',dependencies=api)
    async def endpoint_preview(body:EndpointPreview):
        controller=app.state.controller
        if controller.busy or controller.stopping or preview_lock.locked():raise HTTPException(409,'已有动作或规划进行中')
        if max(abs(x) for x in body.tcp_offset_mm)>500:raise HTTPException(422,'TCP 偏移每轴应在 ±500 mm 内')
        async with preview_lock:
            started=time.monotonic()
            controller.events.add('INFO','ik','开始 IK 路径规划',part=body.part,mode=body.mode,xyz_mm=body.xyz_mm,ik_only=body.ik_only)
            try:
                plan=await asyncio.to_thread(feature('endpoint').preview,**body.model_dump())
                controller.events.add('INFO','ik','IK 路径规划通过',plan_id=plan['id'],part=body.part,
                                      segments=plan['segment_count'],distance_mm=round(plan['distance_mm'],3),
                                      duration_ms=round((time.monotonic()-started)*1000))
                for segment in plan['segments']:
                    controller.events.add('DEBUG','ik','IK 分段目标',plan_id=plan['id'],index=segment['index'],
                                          xyz_mm=segment['target']['xyz_mm'],joint_delta_deg=segment['joint_delta_deg'])
                return plan
            except (ValueError,RuntimeError) as exc:
                controller.events.add('ERROR','ik','IK 路径规划失败',part=body.part,error=str(exc))
                raise HTTPException(422,str(exc)) from exc

    @app.post('/api/control/endpoint',dependencies=api,status_code=202)
    async def endpoint_move(body:EndpointMove,x_control_lease:str|None=Header(default=None)):
        if not body.confirmed:raise HTTPException(422,'请先审阅 IK 预览并确认现场工作空间')
        feature('endpoint')
        return app.state.controller.submit(x_control_lease,'endpoint',plan_id=body.plan_id,speed=body.speed_scale)

    @app.get('/api/endpoint/last-report',dependencies=api)
    async def endpoint_report():return {'report':app.state.controller.backend.last_endpoint_report}

    @app.post('/api/waist/preview', dependencies=api)
    async def preview_lift(body: Lift):
        controller = app.state.controller
        if controller.busy or controller.stopping or preview_lock.locked():
            raise HTTPException(409, '已有动作或抬升规划进行中')
        if not controller.latest.get('healthy'): raise HTTPException(503, '机器人反馈未就绪')
        async with preview_lock:
            try:
                plan, checks = await asyncio.to_thread(controller.backend.preview_lift, body.height_cm)
                return controller.backend.waist.summary(plan, checks)
            except (ValueError, RuntimeError) as exc:
                raise HTTPException(422, str(exc)) from exc

    @app.post('/api/control/lift', dependencies=api, status_code=202)
    async def lift(body: Lift, x_control_lease: str | None = Header(default=None)):
        return app.state.controller.submit(x_control_lease, 'lift', height=body.height_cm, speed=body.speed_scale)

    @app.get('/api/waist/last-report', dependencies=api)
    async def last_lift_report():
        backend = app.state.controller.backend
        report = backend.waist.report if backend.waist and backend.waist.active else backend.last_lift_report
        return {'available': report is not None, 'report': report}

    @app.get('/api/jobs/{job_id}', dependencies=api)
    async def job(job_id: str):
        result = app.state.controller.jobs.get(job_id)
        if result is None: raise HTTPException(404, '命令记录不存在或已淘汰')
        return result

    @app.websocket('/ws/state')
    async def states(ws: WebSocket):
        if not same_origin(ws) or not valid_token(ws):
            await ws.close(code=1008); return
        await ws.accept()
        try:
            while True:
                await ws.send_json(app.state.controller.state())
                await asyncio.sleep(1/settings.state_hz)
        except (WebSocketDisconnect, RuntimeError, OSError):
            pass

    def camera_key(camera):
        if camera not in (*settings.cameras,'head_depth'): raise HTTPException(404, '相机不存在')

    @app.get('/api/cameras/{camera}/snapshot.jpg', dependencies=api)
    async def snapshot(camera: str):
        camera_key(camera)
        frame = app.state.controller.backend.frame(camera)
        if frame is None or time.monotonic()-frame.at > 2: raise HTTPException(503, '暂无新鲜相机图像')
        return Response(frame.jpeg, media_type='image/jpeg', headers={'X-Frame-Sequence': str(frame.sequence)})

    @app.get('/api/cameras/{camera}/stream.mjpg', dependencies=api)
    async def stream(camera: str, request: Request):
        camera_key(camera)
        async def frames():
            sequence = -1
            while not await request.is_disconnected():
                frame = app.state.controller.backend.frame(camera)
                if frame and frame.sequence != sequence and time.monotonic()-frame.at < 2:
                    sequence = frame.sequence
                    yield (b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '+str(len(frame.jpeg)).encode()+b'\r\n\r\n'+frame.jpeg+b'\r\n')
                await asyncio.sleep(1/settings.camera_hz)
        return StreamingResponse(frames(), media_type='multipart/x-mixed-replace; boundary=frame')

    return app
