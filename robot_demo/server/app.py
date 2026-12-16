import asyncio
from contextlib import asynccontextmanager
from pathlib import Path
import secrets
import time
from typing import Annotated, Literal
from urllib.parse import urlsplit

from fastapi import Depends, FastAPI, Header, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, Response, StreamingResponse
from fastapi.exceptions import RequestValidationError
from fastapi.staticfiles import StaticFiles
from fastapi.security import HTTPBearer
from pydantic import BaseModel, ConfigDict, Field

from .backends import MockBackend, create_ros_backend
from .control import Controller, ControlError
from .settings import Settings

STATIC = Path(__file__).resolve().parent.parent / 'static'
PartKey = Literal['l', 'r', 'b', 'h']
Number = Annotated[float, Field(strict=True, allow_inf_nan=False)]


class Body(BaseModel):
    model_config = ConfigDict(extra='forbid')


class Login(Body):
    token: str = Field(min_length=1, max_length=256)


class Lease(Body):
    owner: str = Field(default='网页控制台', min_length=1, max_length=40)


class Power(Body):
    part: PartKey


class Jog(Body):
    part: PartKey
    axis: int = Field(strict=True, ge=1, le=7)
    delta_deg: Number = Field(gt=-10.0000001, lt=10.0000001)
    speed_scale: Number = Field(default=0.01, gt=0, le=0.05)


class Lift(Body):
    height_cm: Number = Field(ge=1, le=30)
    speed_scale: Number = Field(default=0.01, ge=0.001, le=0.02)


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

    app = FastAPI(title='iNex Robot Control Demo', version='1.1.2', lifespan=lifespan,
                  description='单控制租约、全身关节点动、状态 WebSocket 与三路 MJPEG。角度单位为度。')

    def same_origin(connection):
        origin = connection.headers.get('origin')
        return not origin or urlsplit(origin).netloc == connection.headers.get('host')

    def valid_token(connection):
        auth = connection.headers.get('authorization', '')
        token = auth[7:] if auth.startswith('Bearer ') else connection.cookies.get('inex_session', '')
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
        return JSONResponse({'detail': exc.message}, status_code=exc.status)

    @app.exception_handler(RequestValidationError)
    async def validation_error(request, exc):
        # Do not echo raw non-finite JSON numbers (or secrets) in error bodies.
        detail = [{k: item[k] for k in ('loc', 'msg', 'type')} for item in exc.errors()]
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
        response.set_cookie('inex_session', settings.token, httponly=True, samesite='strict',
                            secure=request.url.scheme == 'https', max_age=28800)
        return response

    api = [Depends(authorized)]

    @app.get('/api/config', dependencies=api)
    async def config():
        return {'backend': settings.backend, 'read_only': settings.read_only, 'max_step_deg': settings.max_step_deg,
                'max_speed_scale': 0.05, 'state_hz': settings.state_hz, 'camera_hz': settings.camera_hz,
                'min_lift_cm': 1, 'max_lift_cm': 30, 'max_lift_speed_scale': 0.02,
                'lease_seconds': settings.lease_seconds, 'cameras': settings.cameras}

    @app.get('/api/state', dependencies=api)
    async def state(): return app.state.controller.state()

    @app.post('/api/control/lease', dependencies=api, status_code=201)
    async def acquire(body: Lease): return app.state.controller.acquire(body.owner)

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

    @app.post('/api/control/stop', dependencies=api, status_code=202)
    async def stop(): return app.state.controller.stop()

    preview_lock = asyncio.Lock()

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
        if camera not in settings.cameras: raise HTTPException(404, '相机不存在')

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
