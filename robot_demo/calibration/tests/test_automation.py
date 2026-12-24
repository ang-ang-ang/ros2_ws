"""Automation tests use only rendered MOCK data and HTTP mock transports."""
import asyncio
import copy
import json
import math
from pathlib import Path
import time

import httpx
import numpy as np
import pytest
from fastapi.testclient import TestClient
import yaml

from robot_demo.calibration.automation import (Automation, ControlClient, MockMotion, Sweep,
    align_origin, build_trajectory, state_ready)
from robot_demo.calibration.core import RobotModel
from robot_demo.calibration.engine import Config, Engine, Capture
from robot_demo.calibration.server import create_app
from robot_demo.calibration.sources import MockSource


def config(camera='head',mode='handeye'):
    mount={'head':'head','wrist_a':'right','wrist_b':'left'}[camera]
    return Config(name='自动测试',camera=camera,mode=mode,board={'columns':8,'rows':5,'square_mm':100},
                  mount=mount if mode=='handeye' else None,serial_confirmed=True,board_and_base_fixed=True)


def test_trajectory_checks_every_axis_step_and_return_without_moving():
    async def run():
        motion=MockMotion(MockSource());state=await motion.snapshot()
        for camera,axes,part in [('head',[1,2,3],'h'),('wrist_a',[5,6,7],'r'),('wrist_b',[5,6,7],'l')]:
            p=build_trajectory(state,camera,Sweep(axes=axes))
            q=state['parts'][part]['degrees'].copy()
            assert p['part']==part and p['sample_count']==30
            for s in p['steps']:
                assert 0<abs(s['delta_deg'])<=2.000001
                old=q.copy();q[s['axis']-1]+=s['delta_deg']
                assert q==pytest.approx(s['target_deg'])
                assert all(q[i]==old[i] for i in range(len(q)) if i!=s['axis']-1)
            assert q==pytest.approx(state['parts'][part]['degrees'])
            assert sum(x['role']=='train' for x in p['poses'])==24
            assert sum(x['role']=='validation' for x in p['poses'])==6
        assert motion.power is None and motion.lease is None
    asyncio.run(run())


def test_trajectory_refuses_limits_bad_axis_and_bad_backend():
    async def run():
        state=await MockMotion(MockSource()).snapshot()
        state_ready(state,'mock',idle=True)
        with pytest.raises(ValueError,match='后端'):state_ready(state,'ros')
        bad=copy.deepcopy(state);bad['control']['leased']=True
        with pytest.raises(ValueError,match='独占'):state_ready(bad,'mock',idle=True)
        with pytest.raises(ValueError,match='J5'):build_trajectory(state,'wrist_a',Sweep(axes=[1,2]))
        bad=copy.deepcopy(state);bad['parts']['h']['degrees'][0]=171
        with pytest.raises(ValueError,match='超限'):build_trajectory(bad,'head',Sweep(axes=[1,2]))
        bad['parts']['h']['degrees'][0]=165
        with pytest.raises(ValueError,match='余量'):build_trajectory(bad,'head',Sweep(axes=[1,2]))
    asyncio.run(run())


def test_head_start_pose_reports_numeric_limit_and_accepts_smaller_amplitude():
    async def run():
        state=await MockMotion(MockSource()).snapshot()
        head=state['parts']['h']
        head.update(degrees=[2.10679,-14.90489,2.94304],
                    lower_deg=[-44,-27,-14],upper_deg=[44,27,14])
        original=copy.deepcopy(state)
        with pytest.raises(ValueError) as error:
            build_trajectory(state,'head',Sweep(axes=[1,2,3],amplitude_deg=12))
        message=str(error.value)
        assert 'J2' in message and 'J3' in message and '±10.05°' in message
        assert '14.943' in message and '13.000' in message and '1° 余量' in message
        plan=build_trajectory(state,'head',Sweep(axes=[1,2,3],amplitude_deg=10))
        for step in plan['steps']:
            assert np.all(np.array(step['target_deg']) >= np.array(head['lower_deg'])+1)
            assert np.all(np.array(step['target_deg']) <= np.array(head['upper_deg'])-1)
        assert state==original
    asyncio.run(run())


def test_real_urdf_planned_fk_and_diversity_are_checked_offline():
    async def run():
        base=Path(__file__).resolve().parents[2]/'artifacts/camera_calibration_20261216'
        model=RobotModel(base/'robot.urdf',yaml.safe_load((base/'robot_model.yaml').read_text())['robot_model']['groups'])
        state=await MockMotion(MockSource()).snapshot()
        positions={f'{prefix}_{i+1}':0. for prefix,n in [('head',3),('left',7),('right',7),('body',5)] for i in range(n)}
        state['parts']['h']['lower_deg']=[-20,-20,-20];state['parts']['h']['upper_deg']=[20,20,20]
        p=build_trajectory(state,'head',Sweep(axes=[1,2,3]),model,positions)
        assert p['mount_bounds_m'] and p['rotation_diversity']['sufficient']
        with pytest.raises(ValueError,match='激励不足'):
            build_trajectory(state,'head',Sweep(axes=[1,2],amplitude_deg=2),model,positions)
    asyncio.run(run())


def test_head_near_pitch_limit_can_use_two_other_axes_without_relaxing_guards():
    async def run():
        root=Path(__file__).resolve().parents[2]
        model=RobotModel(root/'models/f1.urdf',yaml.safe_load((root/'models/f1_groups.yaml').read_text())['robot_model']['groups'],
                         yaml.safe_load((root/'calibration/profiles/f1_head.yaml').read_text()))
        state=await MockMotion(MockSource()).snapshot()
        head=state['parts']['h'];head.update(degrees=[.3123564,-19.4246898,.0038775],
            lower_deg=[-44,-27,-14],upper_deg=[44,27,14])
        original=copy.deepcopy(state)
        positions={f'{prefix}_{i+1}':0. for prefix,n in [('body',5),('head',3),('left',7),('right',7)] for i in range(n)}
        positions.update({name:math.radians(value) for name,value in zip(head['names'],head['degrees'])})
        with pytest.raises(ValueError,match='6.57'):
            build_trajectory(state,'head',Sweep(axes=[1,2,3],amplitude_deg=10),model,positions)
        with pytest.raises(ValueError,match='激励不足'):
            build_trajectory(state,'head',Sweep(axes=[1,2,3],amplitude_deg=6),model,positions)
        plan=build_trajectory(state,'head',Sweep(axes=[1,3],amplitude_deg=10),model,positions)
        assert plan['rotation_diversity']['sufficient'] and plan['sample_count']==30
        assert all(step['axis'] in (1,3) and abs(step['target_deg'][1]-head['degrees'][1])<1e-9 for step in plan['steps'])
        assert state==original
    asyncio.run(run())


def test_origin_tracking_handles_180_reversal_but_not_large_jumps():
    previous=np.mgrid[0:8,0:5].T.reshape(-1,2)*30.+[150,120]
    aligned,reverse=align_origin(previous,(previous+[4,2])[::-1],(640,480))
    assert reverse and aligned==pytest.approx(previous+[4,2])
    with pytest.raises(ValueError,match='跳变'):align_origin(previous,previous+[250,200],(640,480))


def test_preview_and_start_acks_revalidate_pose_session_and_mapping(tmp_path):
    async def run():
        source=MockSource();engine=Engine(source,tmp_path);auto=Automation(engine,'key')
        s=engine.create(config());plan=await auto.preview(s['id'],Sweep(axes=[1,2,3]))
        assert auto.motion.lease is None and auto.motion.power is None
        with pytest.raises(ValueError,match='审阅'):await auto.start(plan['id'],False)
        auto.motion.parts['h']['degrees'][0]=2
        with pytest.raises(ValueError,match='姿态'):await auto.start(plan['id'],True)
        auto.motion.parts['h']['degrees'][0]=0
        engine.capture(s['id'],Capture())
        with pytest.raises(ValueError,match='会话已变化'):await auto.start(plan['id'],True)
        with pytest.raises(ValueError,match='空会话'):await auto.preview(s['id'],Sweep(axes=[1,2,3]))
        wrong=config('wrist_a');wrong.mount='left';s=engine.create(wrong)
        with pytest.raises(ValueError,match='法兰不一致'):await auto.preview(s['id'],Sweep(axes=[5,6,7]))
        await auto.close();engine.close()
    asyncio.run(run())


def test_full_mock_auto_capture_solve_and_report(tmp_path):
    async def run():
        source=MockSource();engine=Engine(source,tmp_path);auto=Automation(engine,'key')
        async def fast_pause(seconds): auto.guard();await asyncio.sleep(.001)
        auto._pause=fast_pause
        s=engine.create(config('wrist_b'));plan=await auto.preview(s['id'],Sweep(axes=[5,6,7],training=28,validation=8))
        response=await auto.start(plan['id'],True);secret=response['heartbeat_token']
        assert secret not in json.dumps(auto.status())
        while not auto.task.done():
            auto.heartbeat(secret)
            await asyncio.sleep(.05)
        run=auto.status()['run'];assert run['status']=='completed',run['error']
        s=engine.detail(s['id']);assert s['counts']=={'train':28,'validation':8,'excluded':0}
        assert s['result']['status']=='candidate_pass'
        assert len(list((tmp_path/s['id']).glob('automation_*.json')))==1
        assert auto.motion.power is None and auto.motion.lease is None
        assert engine.automation_session is None
        assert auto.motion.parts['l']['degrees']==pytest.approx([0.]*7)
        assert auto.heartbeat(secret)['run']['status']=='completed'
        await auto.close();engine.close()
    asyncio.run(run())


@pytest.mark.parametrize('cause',['stop','heartbeat','vision','move_failure'])
def test_abort_paths_stop_release_and_do_not_auto_return(tmp_path,cause):
    async def run():
        source=MockSource();engine=Engine(source,tmp_path);auto=Automation(engine,'key')
        s=engine.create(config());plan=await auto.preview(s['id'],Sweep(axes=[1,2,3],training=12,validation=3))
        if cause=='vision':
            original=auto.visual
            async def broken(session,previous=None):
                if auto.motion.lease:raise ValueError('测试棋盘丢失')
                return await original(session,previous)
            auto.visual=broken
        if cause=='move_failure':
            original=auto.motion.command
            async def broken(kind,body,guard):
                if kind=='jog':raise RuntimeError('测试动作失败')
                return await original(kind,body,guard)
            auto.motion.command=broken
        response=await auto.start(plan['id'],True)
        with pytest.raises(ValueError):auto.heartbeat('wrong')
        with pytest.raises(ValueError,match='自动流程'):engine.capture(s['id'],Capture())
        with pytest.raises(ValueError,match='自动流程'):engine.submit(s['id'],'handeye')
        if cause=='stop':await asyncio.sleep(.02);await auto.stop()
        elif cause=='heartbeat':auto.browser_deadline=0
        for _ in range(1000):
            if auto.task.done():break
            if cause!='heartbeat' and auto.running:auto.heartbeat(response['heartbeat_token'])
            await asyncio.sleep(.01)
        assert auto.task.done()
        run=auto.status()['run'];assert run['status'] in ('failed','cancelled'),run
        assert run['samples_done']==0
        assert auto.motion.power is None and auto.motion.lease is None
        assert engine.automation_session is None
        await auto.close();engine.close()
    asyncio.run(run())


def test_control_transport_uses_lease_scoped_release_and_job_result():
    async def run():
        calls=[]
        def handler(request):
            calls.append((request.method,request.url.path,request.headers.get('x-control-lease')))
            if request.url.path=='/api/control/lease' and request.method=='POST':return httpx.Response(201,json={'id':'secret-lease'})
            if request.url.path=='/api/control/jog':return httpx.Response(202,json={'id':'job'})
            if request.url.path=='/api/jobs/job':return httpx.Response(200,json={'status':'failed','error':'vendor fault'})
            return httpx.Response(200,json={})
        http=httpx.AsyncClient(base_url='http://control',transport=httpx.MockTransport(handler))
        c=ControlClient('key',client=http);await c.acquire();await c.renew()
        with pytest.raises(RuntimeError,match='vendor fault'):await c.command('jog',{},lambda:None)
        await c.release();assert c.lease is None
        assert ('DELETE','/api/control/lease','secret-lease') in calls
        assert not any(path=='/api/control/stop' for _,path,_ in calls)
        await c.close()
    asyncio.run(run())


def test_auto_api_requires_auth_and_never_starts_from_preview(tmp_path):
    with TestClient(create_app('key',tmp_path)) as client:
        assert client.get('/api/automation').status_code==401
        client.headers['Authorization']='Bearer key'
        s=client.post('/api/sessions',json=config().model_dump()).json()
        p=client.post('/api/automation/preview',json={'session_id':s['id'],'axes':[1,2,3]})
        assert p.status_code==200,p.text
        assert not client.get('/api/automation').json()['running']
        assert client.post('/api/automation/start',json={'plan_id':p.json()['id']}).status_code==422
        assert client.post('/api/automation/start',headers={'Origin':'http://evil'},json={'plan_id':p.json()['id'],'confirmed':True}).status_code==403


def test_stop_api_preserves_source_and_accepts_legacy_empty_body(tmp_path):
    with TestClient(create_app('key',tmp_path)) as client:
        reasons=[]
        async def stop(reason):
            reasons.append(reason)
            return {'running':False,'run':None}
        client.app.state.automation.stop=stop
        assert client.post('/api/automation/stop',json={'source':'page_hidden'}).status_code==401
        client.headers['Authorization']='Bearer key'
        assert client.post('/api/automation/stop',json={'source':'unknown'}).status_code==422
        assert not reasons
        assert client.post('/api/automation/stop').status_code==200
        assert client.post('/api/automation/stop',json={}).status_code==200
        for source in ['button','page_hidden','page_closed']:
            assert client.post('/api/automation/stop',json={'source':source}).status_code==200
        assert reasons[:3]==['用户点击停止自动标定']*3
        assert '进入后台' in reasons[3] and '关闭或导航离开' in reasons[4]
