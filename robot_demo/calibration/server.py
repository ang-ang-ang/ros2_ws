"""FastAPI calibration workbench; optional reviewed automation via control lease."""
import asyncio
import base64
from contextlib import asynccontextmanager
import json
from pathlib import Path
import secrets
import time
from typing import Literal
from urllib.parse import urlsplit

import cv2
import numpy as np
from fastapi import Depends, FastAPI, HTTPException, Query, Request
from fastapi.exceptions import RequestValidationError
from fastapi.responses import FileResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, ConfigDict

from .core import Board, detect, stationary_joint_sample
from .engine import Capture, Config, Engine
from .sources import CAMERAS, MockSource
from .rgbd import collect_pair
from .automation import Automation, Sweep

WEB=Path(__file__).resolve().parent/'web'


class Login(BaseModel):
    model_config=ConfigDict(extra='forbid')
    token:str


class Change(BaseModel):
    model_config=ConfigDict(extra='forbid')
    role:Literal['train','validation','excluded']|None=None
    reverse:bool|None=None


class Solve(BaseModel):
    model_config=ConfigDict(extra='forbid')
    action:Literal['fit_intrinsics','validate_intrinsics','handeye','depth_validate','depth_fit']
    method:Literal['park','tsai','horaud']='park'


class AutoPreview(Sweep):
    session_id:str


class AutoStart(BaseModel):
    model_config=ConfigDict(extra='forbid')
    plan_id:str
    confirmed:bool=False


class AutoHeartbeat(BaseModel):
    model_config=ConfigDict(extra='forbid')
    heartbeat_token:str


class AutoStop(BaseModel):
    model_config=ConfigDict(extra='forbid')
    source:Literal['button','page_hidden','page_closed']='button'


def create_app(token,directory,source_factory=MockSource,model=None,control_url='http://127.0.0.1:8000',motion_factory=None):
    if not token:raise ValueError('标定服务必须配置 API 密钥')
    @asynccontextmanager
    async def lifespan(app):
        cv2.setNumThreads(1)
        source=await asyncio.to_thread(source_factory)
        engine=Engine(source,directory,model)
        app.state.source=source;app.state.engine=engine
        app.state.automation=Automation(engine,token,control_url,motion_factory(source) if motion_factory else None)
        try:yield
        finally:
            await app.state.automation.close()
            await asyncio.to_thread(engine.close)
            await asyncio.to_thread(source.close)
    app=FastAPI(title='iNex 相机标定工作台',version='1.1.0',lifespan=lifespan,
                description='原图与反馈采集、内参/手眼/深度验证；自动流程经轨迹确认后通过控制服务独占租约移动头部或腕部')
    def same_origin(request):
        origin=request.headers.get('origin')
        return not origin or urlsplit(origin).netloc==request.headers.get('host')
    def authorized(request:Request):
        if not same_origin(request):raise HTTPException(403,'不接受跨来源请求')
        auth=request.headers.get('authorization','')
        cookie='inex_calibration_'+app.state.source.backend
        actual=auth[7:] if auth.startswith('Bearer ') else request.cookies.get(cookie,request.cookies.get('inex_calibration',''))
        if not actual or not secrets.compare_digest(actual.encode(),token.encode()):raise HTTPException(401,'请输入现有机器人 API 密钥')
    api=[Depends(authorized)]
    @app.middleware('http')
    async def headers(request,call_next):
        response=await call_next(request)
        response.headers.update({'Cache-Control':'no-store','X-Content-Type-Options':'nosniff',
                                 'Referrer-Policy':'no-referrer','X-Frame-Options':'DENY'})
        return response
    @app.exception_handler(ValueError)
    async def invalid(request,exc):return JSONResponse({'detail':str(exc)},status_code=422)
    @app.exception_handler(RequestValidationError)
    async def invalid_request(request,exc):
        return JSONResponse({'detail':[{'loc':list(e['loc']),'msg':e['msg']} for e in exc.errors()]},status_code=422)
    @app.get('/',include_in_schema=False)
    async def index():return FileResponse(WEB/'index.html')
    app.mount('/static',StaticFiles(directory=WEB),name='static')
    @app.get('/healthz')
    async def health():return {'ok':True,'backend':app.state.source.backend,'hardware_access':'read_only_unless_auto_started','version':'1.1.0',
                               'features':['teleop_collection_guidance','handeye_quality_review','paired_raw_depth_capture','adaptive_visual_coverage'],
                               'manual_capture_hardware_access':'read_only'}
    @app.post('/api/session')
    async def login(body:Login,request:Request):
        if not same_origin(request):raise HTTPException(403,'不接受跨来源请求')
        if not secrets.compare_digest(body.token.encode(),token.encode()):raise HTTPException(401,'密钥不正确')
        response=JSONResponse({'authenticated':True})
        response.set_cookie('inex_calibration_'+app.state.source.backend,token,httponly=True,samesite='strict',secure=request.url.scheme=='https',max_age=28800)
        return response
    @app.get('/api/status',dependencies=api)
    async def status():
        cameras={}
        for key,spec in CAMERAS.items():
            try:
                frame=await asyncio.to_thread(app.state.source.frame,key)
                cameras[key]={**spec,'available':True,'width':frame.info['width'],'height':frame.info['height'],
                              'frame_id':frame.frame_id,'age_ms':round((time.monotonic()-frame.received)*1000)}
            except ValueError as exc:cameras[key]={**spec,'available':False,'error':str(exc)}
            try:
                depth=await asyncio.to_thread(app.state.source.frame,key,None,'depth')
                cameras[key]['depth']={'available':True,'width':depth.info['width'],'height':depth.info['height'],
                                       'encoding':depth.encoding,'frame_id':depth.frame_id}
            except ValueError as exc:cameras[key]['depth']={'available':False,'error':str(exc)}
        return {'backend':app.state.source.backend,'cameras':cameras,'hardware_access':'read_only_unless_auto_started',
                'board_default':{'columns':8,'rows':5,'square_mm':100},'model_sha256':model.sha256 if model else None,
                'kinematics':model.metadata() if model else None,
                'depth_scales':getattr(app.state.source,'depth_scales',{}),
                'mount_frames':{k:model.groups[k]['ee_frame'] for k in ('left','right','head')} if model else {},
                'active_job':app.state.engine.active_job,'automation':app.state.automation.status()}
    @app.get('/api/automation',dependencies=api)
    async def automation_status():return app.state.automation.status()
    @app.post('/api/automation/preview',dependencies=api)
    async def automation_preview(body:AutoPreview):
        try:return await app.state.automation.preview(body.session_id,Sweep.model_validate(body.model_dump(exclude={'session_id'})))
        except RuntimeError as exc:raise HTTPException(409,str(exc)) from exc
    @app.post('/api/automation/start',dependencies=api,status_code=202)
    async def automation_start(body:AutoStart):
        try:return await app.state.automation.start(body.plan_id,body.confirmed)
        except RuntimeError as exc:raise HTTPException(409,str(exc)) from exc
    @app.post('/api/automation/heartbeat',dependencies=api)
    async def automation_heartbeat(body:AutoHeartbeat):return app.state.automation.heartbeat(body.heartbeat_token)
    @app.post('/api/automation/stop',dependencies=api)
    async def automation_stop(body:AutoStop|None=None):
        source=body.source if body else 'button'
        reason={'button':'用户点击停止自动标定',
                'page_hidden':'发起采样的标定页面进入后台，停止并下电',
                'page_closed':'发起采样的标定页面关闭或导航离开，停止并下电'}[source]
        return await app.state.automation.stop(reason)
    @app.get('/api/live/{camera}',dependencies=api)
    async def live(camera:Literal['head','wrist_a','wrist_b'],columns:int=8,rows:int=5,square_mm:float=100,reverse:bool=False,session_id:str|None=None):
        session=app.state.engine.session_snapshot(session_id) if session_id else None
        if session and (session['config']['camera']!=camera or session['config']['mode']=='depth'):
            raise ValueError('预览相机/类型与所选会话不匹配')
        board=Board.model_validate(session['config']['board']) if session else Board(columns=columns,rows=rows,square_mm=square_mm)
        columns,rows=board.columns,board.rows
        def render():
            frame=app.state.source.frame(camera,board);image=frame.image.copy()
            corners,quality=detect(image,board,reverse)
            if corners is not None:
                cv2.drawChessboardCorners(image,(columns,rows),corners.reshape(-1,1,2),True)
                origin=tuple(np.round(corners[0]).astype(int));cv2.circle(image,origin,10,(220,0,230),3)
                cv2.putText(image,'ORIGIN 0',origin,cv2.FONT_HERSHEY_SIMPLEX,.6,(220,0,230),2)
                cv2.arrowedLine(image,origin,tuple(np.round(corners[columns-1]).astype(int)),(0,0,230),2)
                cv2.arrowedLine(image,origin,tuple(np.round(corners[(rows-1)*columns]).astype(int)),(0,200,0),2)
            G=None
            try:
                joint,stability=stationary_joint_sample(app.state.source.joints(),frame.stamp)
                if session and session['config']['mode']=='handeye':
                    if app.state.source.backend=='mock':G=app.state.source.mock_mount(board)
                    elif model:G,_=model.fk(joint['positions'],session['config']['mount'])
                    else:raise ValueError('机器人模型未加载，不能匹配法兰位姿')
                stability['ready']=True
            except ValueError as exc:stability={'ready':False,'error':str(exc)}
            rgbd=None
            if session and session['config'].get('record_depth',False):
                try:
                    _,evidence=collect_pair(app.state.source,camera,frame,board,session['config'].get('rgbd_max_skew_ms',80))
                    rgbd={'ready':True,'pairing':evidence['pairing'],'warnings':evidence['warnings'],
                          'cross_validation_ready':evidence['cross_validation_ready']}
                except ValueError as exc:rgbd={'ready':False,'error':str(exc)}
            guidance=app.state.engine.live_guidance(session,frame,corners,quality,stability,G) if session and session['config']['mode']=='handeye' else None
            if guidance and rgbd and not rgbd['ready']:
                guidance['capture_ready']=False;guidance['blockers'].append(rgbd['error'])
            ok,jpeg=cv2.imencode('.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,85])
            if not ok:raise ValueError('预览编码失败')
            return {'image_base64':base64.b64encode(jpeg).decode(),'quality':quality,'stability':stability,
                    'frame_id':frame.frame_id,'stamp':frame.stamp,'sequence':frame.sequence,
                    'camera_info':frame.info,'backend':app.state.source.backend,'rgbd':rgbd,'guidance':guidance}
        return await asyncio.to_thread(render)
    @app.get('/api/raw/{camera}.jpg',dependencies=api)
    async def raw(camera:Literal['head','wrist_a','wrist_b'],depth:bool=False):
        frame=await asyncio.to_thread(app.state.source.frame,camera,None,'depth' if depth else 'color')
        image=frame.image
        if depth:
            good=image[np.isfinite(image)&(image>0)]
            if not len(good):raise ValueError('没有有效深度')
            lo,hi=np.percentile(good,[5,95]);hi=max(hi,lo+1)
            image=cv2.applyColorMap(np.clip((image.astype(float)-lo)/(hi-lo)*255,0,255).astype(np.uint8),cv2.COLORMAP_TURBO)
        ok,buf=await asyncio.to_thread(cv2.imencode,'.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,75])
        if not ok:raise ValueError('预览编码失败')
        return Response(buf.tobytes(),media_type='image/jpeg')
    @app.post('/api/mock/advance',dependencies=api)
    async def advance():
        if app.state.automation.running:raise ValueError('自动流程执行中，不能切换模拟姿态')
        if app.state.source.backend!='mock':raise HTTPException(403,'真机标定服务不会发送运动')
        app.state.source.advance();return {'simulated':True}
    @app.get('/api/robot/pose',dependencies=api)
    async def robot_pose(camera:Literal['head','wrist_a','wrist_b']='head',mount:Literal['head','left','right']='head'):
        def read():
            frame=app.state.source.frame(camera)
            joint,sync=stationary_joint_sample(app.state.source.joints(),frame.stamp)
            if app.state.source.backend=='mock':G=app.state.source.mock_mount(Board(columns=8,rows=5,square_mm=100));required=['mock_joint']
            else:G,required=model.fk(joint['positions'],mount)
            return {'B_T_G':G.tolist(),'positions_rad':joint['positions'],'joint_stamp':joint['stamp'],
                    'image_stamp':frame.stamp,'synchronization':sync,'required_urdf_joints':required,
                    'base_frame':'base_link','mount_frame':model.groups[mount]['ee_frame'] if model else 'MOCK_mount'}
        return await asyncio.to_thread(read)
    @app.get('/api/sessions',dependencies=api)
    async def sessions():return app.state.engine.listing()
    @app.post('/api/sessions',dependencies=api,status_code=201)
    async def create(config:Config):return await asyncio.to_thread(app.state.engine.create,config)
    @app.get('/api/sessions/{ident}',dependencies=api)
    async def detail(ident:str):return await asyncio.to_thread(app.state.engine.detail,ident)
    @app.get('/api/sessions/{ident}/assessment',dependencies=api)
    async def data_assessment(ident:str):
        return await asyncio.to_thread(app.state.engine.assess,app.state.engine.session_snapshot(ident))
    @app.post('/api/sessions/{ident}/capture',dependencies=api)
    async def capture(ident:str,body:Capture):return await asyncio.to_thread(app.state.engine.capture,ident,body)
    @app.patch('/api/sessions/{ident}/samples/{sample_id}',dependencies=api)
    async def change(ident:str,sample_id:str,body:Change):
        return await asyncio.to_thread(app.state.engine.change_sample,ident,sample_id,body.role,body.reverse)
    @app.get('/api/sessions/{ident}/samples/{sample_id}.png',dependencies=api)
    async def sample(ident:str,sample_id:str):return FileResponse(app.state.engine.image(ident,sample_id),media_type='image/png')
    @app.get('/api/sessions/{ident}/samples/{sample_id}/depth/raw',dependencies=api)
    async def sample_depth(ident:str,sample_id:str):
        path=app.state.engine.depth_image(ident,sample_id)
        return FileResponse(path,media_type='image/png' if path.suffix=='.png' else 'application/octet-stream',filename=path.name)
    @app.get('/api/sessions/{ident}/samples/{sample_id}/depth/preview.png',dependencies=api)
    async def sample_depth_preview(ident:str,sample_id:str):
        data=await asyncio.to_thread(app.state.engine.depth_preview,ident,sample_id)
        return Response(data,media_type='image/png')
    @app.get('/api/sessions/{ident}/samples/{sample_id}/thumbnail.jpg',dependencies=api)
    async def thumbnail(ident:str,sample_id:str):
        original=app.state.engine.image(ident,sample_id)
        thumb=original.with_name(original.stem+'_thumb.jpg')
        return FileResponse(thumb if thumb.is_file() else original,media_type='image/jpeg' if thumb.is_file() else 'image/png')
    @app.post('/api/sessions/{ident}/solve',dependencies=api,status_code=202)
    async def solve(ident:str,body:Solve):return app.state.engine.submit(ident,body.action,body.method)
    @app.get('/api/jobs/{ident}',dependencies=api)
    async def job(ident:str):return app.state.engine.job(ident)
    @app.get('/api/sessions/{ident}/export.zip',dependencies=api)
    async def export(ident:str):
        data=await asyncio.to_thread(app.state.engine.export,ident)
        return Response(data,media_type='application/zip',headers={'Content-Disposition':f'attachment; filename="inex-calibration-{ident}.zip"'})
    return app
