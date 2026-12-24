"""Bounded visual next-view policy; all actuation uses explicit MOCK geometry."""
import asyncio
import copy
from pathlib import Path
import time

import cv2
import numpy as np
import pytest

from robot_demo.calibration.adaptive import Geometry,Memory,footprint,prepare,project,cells
from robot_demo.calibration.automation import Automation,MockMotion,Sweep
from robot_demo.calibration.core import Board,pose,camera_matrix
from robot_demo.calibration.engine import Config,Engine
from robot_demo.calibration.sources import MockSource

BOARD=Board(columns=8,rows=5,square_mm=100)


def setup(tmp_path,camera='head',grid=3):
    source=MockSource();engine=Engine(source,tmp_path)
    session=engine.create(Config(name='adaptive',camera=camera,mode='handeye',board=BOARD,
        mount={'head':'head','wrist_a':'right','wrist_b':'left'}[camera],serial_confirmed=True,board_and_base_fixed=True))
    frame=source.frame(camera,BOARD)
    from robot_demo.calibration.core import detect
    corners=detect(frame.image,BOARD)[0]
    state=asyncio.run(MockMotion(source).snapshot())
    spec=Sweep(strategy='adaptive',axes=[1,2,3] if camera=='head' else [5,6,7],amplitude_deg=30,
        grid_size=grid,step_deg=4,speed_scale=.03,settle_seconds=.4,training=12,validation=3)
    return engine,session,state,frame,corners,spec


def test_envelope_is_asymmetric_and_does_not_relax_real_limits(tmp_path):
    engine,s,state,frame,corners,spec=setup(tmp_path)
    state['parts']['h'].update(degrees=[.3,-19.425,0.],lower_deg=[-44,-27,-14],upper_deg=[44,27,14])
    original=copy.deepcopy(state)
    geometry=Geometry(engine,s,state,{},frame,corners,spec)
    assert geometry.lower[1]==pytest.approx(-25.95) and geometry.upper[1]==pytest.approx(10.575)
    assert geometry.lower[2]==pytest.approx(-12.95) and geometry.upper[2]==pytest.approx(12.95)
    with pytest.raises(ValueError,match='活动范围'):geometry.validate_q([0,-29.,0])
    assert state==original;engine.close()


@pytest.mark.parametrize('grid',[3,4])
def test_grid_memory_counts_actual_corners_and_centers_separately(tmp_path,grid):
    engine,s,state,frame,corners,spec=setup(tmp_path,grid=grid)
    memory=Memory(frame.info,grid)
    memory.add({'id':'real-observation','role':'train','corners':corners.tolist(),'_board':BOARD.model_dump()},[0,0,0])
    report=memory.summary()
    assert sum(report['groups']['train']['center_hits'])==1
    assert sum(report['groups']['train']['sample_hits'])>1
    assert len(report['groups']['train']['sample_hits'])==grid*grid
    assert report['training_hull_fraction']>0
    assert report['groups']['validation']['samples']==0
    engine.close()


def test_predictive_route_respects_full_board_and_every_joint_step(tmp_path):
    engine,s,state,frame,corners,spec=setup(tmp_path)
    geometry=Geometry(engine,s,state,{},frame,corners,spec);memory=Memory(frame.info,3)
    candidate=geometry.choose(memory,'train');assert candidate
    q=geometry.current.copy()
    for step in candidate['steps']:
        target=np.array(step['target_deg']);assert np.count_nonzero(abs(target-q)>.001)==1
        assert np.max(abs(target-q))<=spec.step_deg+1e-6
        assert .005<=step['speed_scale']<=spec.speed_scale
        assert geometry.visible(footprint(BOARD,geometry.predict(target),frame.info));q=target
    impossible=geometry.current.copy();impossible[0]=geometry.upper[0]
    predicted=geometry.predict(impossible)
    if not geometry.visible(footprint(BOARD,predicted,frame.info)):
        with pytest.raises(ValueError):geometry.route(impossible)
    engine.close()


def test_unknown_camera_must_learn_axis_before_predicting_motion(tmp_path):
    engine,s,state,frame,corners,spec=setup(tmp_path)
    geometry=Geometry(engine,s,state,{},frame,corners,spec)
    original_world=geometry.world.copy();X=geometry.X.copy();geometry.X=None;geometry.world=None
    q=geometry.current.copy();q[0]+=.5
    with pytest.raises(ValueError,match='尚未学习'):geometry.predict(q)
    C=np.linalg.inv(geometry.mount_at(q)@X)@original_world
    observed=project(BOARD.points().astype(float),C,frame.info)
    assert geometry.observe(q,observed) is None
    assert 0 in geometry.learned
    future=q.copy();future[0]+=.5
    assert np.isfinite(geometry.predict(future)).all()
    too_far=q.copy();too_far[0]+=20
    with pytest.raises(ValueError,match='可信半径'):geometry.predict(too_far)
    engine.close()


def test_speed_reduces_near_frame_edge_and_never_exceeds_cap(tmp_path):
    engine,s,state,frame,corners,spec=setup(tmp_path)
    geometry=Geometry(engine,s,state,{},frame,corners,spec)
    central=np.array([[100,100],[500,100],[500,380],[100,380]],float)
    edge=central.copy();edge[:,0]-=80
    assert .005<=geometry.speed(edge,4)<geometry.speed(central,4)<=.03
    geometry.errors=[20.]
    assert geometry.speed(central,4)<.03
    engine.close()


def test_preview_is_policy_envelope_not_fabricated_complete_trajectory(tmp_path):
    engine,s,state,frame,corners,spec=setup(tmp_path,grid=4)
    plan=prepare(engine,s,state,{},frame,corners,spec)
    assert plan['strategy']=='adaptive' and not plan['steps']
    assert plan['adaptive']['grid_size']==4
    assert plan['adaptive']['max_speed_scale']==.03
    assert plan['adaptive']['sample_budget']==15
    assert engine.detail(s['id'])['samples']==[]
    engine.close()


@pytest.mark.parametrize('camera,grid,learn_model',[('head',3,False),('wrist_a',4,False),('wrist_b',3,True)])
def test_complete_mock_adaptive_run_saves_rgbd_memory_and_returns(tmp_path,camera,grid,learn_model):
    async def run():
        engine,s,state,frame,corners,spec=setup_sync(tmp_path,camera,grid)
        if learn_model:
            with engine.source.lock:
                engine.source.z*=1.4;engine.source.offset[:]=0
        auto=Automation(engine,'test')
        async def pause(t):auto.guard();await asyncio.sleep(.001)
        auto._pause=pause
        plan=await auto.preview(s['id'],spec)
        if learn_model:
            policy=auto.plans[plan['id']]['trajectory']['adaptive']
            policy['T_mount_color']=None;policy['model_kind']='learned_image_jacobian'
        response=await auto.start(plan['id'],True)
        while not auto.task.done():auto.heartbeat(response['heartbeat_token']);await asyncio.sleep(.03)
        record=auto.status()['run'];assert record['status'] in ('completed','needs_review'),record['error']
        session=engine.detail(s['id']);assert record['samples_done']==15,record.get('adaptive',{}).get('warning')
        assert session['rgbd_summary']['paired']==15
        assert record['adaptive']['coverage']['groups']['train']['samples']==12
        assert record['adaptive']['coverage']['groups']['validation']['samples']==3
        assert session['adaptive_collection']['run_id']==record['id']
        assert {v['sample_id'] for v in session['adaptive_collection']['observations']}=={v['id'] for v in session['samples']}
        if learn_model:assert set(record['adaptive']['learned_axes'])>={5,6,7}
        assert len(record['adaptive']['coverage']['groups']['train']['sample_hits'])==grid*grid
        assert record['steps_done']<record['plan']['trajectory']['command_count']
        assert not record['error'] and auto.motion.lease is None and auto.motion.power is None
        assert np.max(abs(np.array(auto.motion.parts[plan['trajectory']['part']]['degrees'])-plan['trajectory']['origin_deg']))<=.3
        assert (engine.directory/s['id']/('automation_'+record['id']+'.json')).is_file()
        await auto.close();engine.close()
    asyncio.run(run())


def setup_sync(tmp_path,camera='head',grid=3):
    # setup() creates a standalone event loop; this variant is used in async tests.
    source=MockSource();engine=Engine(source,tmp_path)
    session=engine.create(Config(name='adaptive',camera=camera,mode='handeye',board=BOARD,
        mount={'head':'head','wrist_a':'right','wrist_b':'left'}[camera],serial_confirmed=True,board_and_base_fixed=True))
    spec=Sweep(strategy='adaptive',axes=[1,2,3] if camera=='head' else [5,6,7],amplitude_deg=30,
        grid_size=grid,step_deg=4,speed_scale=.03,settle_seconds=.4,training=12,validation=3)
    return engine,session,None,None,None,spec


def test_adaptive_board_loss_stops_without_blind_return(tmp_path):
    async def run():
        engine,s,_,_,_,spec=setup_sync(tmp_path);auto=Automation(engine,'test')
        async def pause(t):auto.guard();await asyncio.sleep(.001)
        auto._pause=pause;original=auto.motion.command;sent=[]
        async def command(kind,body,guard):
            sent.append(kind);await original(kind,body,guard)
            if kind=='jog':engine.source.frame=lambda *a,**k: (_ for _ in ()).throw(ValueError('测试：棋盘丢失'))
        auto.motion.command=command
        plan=await auto.preview(s['id'],spec);response=await auto.start(plan['id'],True)
        while not auto.task.done():auto.heartbeat(response['heartbeat_token']);await asyncio.sleep(.03)
        record=auto.status()['run'];assert record['status']=='failed' and '棋盘丢失' in record['error']
        assert sent.count('jog')==1 and auto.motion.lease is None and auto.motion.power is None
        assert engine.detail(s['id'])['counts']['train']==1
        await auto.close();engine.close()
    asyncio.run(run())


def test_uncalibrated_camera_learns_with_half_degree_probes_and_cancels(tmp_path):
    async def run():
        engine,s,_,_,_,spec=setup_sync(tmp_path,'wrist_b');auto=Automation(engine,'test');commands=[]
        with engine.source.lock:
            engine.source.z*=1.4;engine.source.offset[:]=0
        async def pause(t):auto.guard();await asyncio.sleep(.001)
        auto._pause=pause;original=auto.motion.command
        async def command(kind,body,guard):
            if kind=='jog':commands.append(dict(body))
            await original(kind,body,guard)
        auto.motion.command=command
        plan=await auto.preview(s['id'],spec)
        # Hide only the controller's simulated model; the renderer retains its
        # independent exact physical scene so this exercises actual learning.
        policy=auto.plans[plan['id']]['trajectory']['adaptive']
        policy['T_mount_color']=None;policy['model_kind']='learned_image_jacobian'
        response=await auto.start(plan['id'],True)
        stopped=False
        while not auto.task.done():
            auto.heartbeat(response['heartbeat_token'])
            if auto.run['steps_done']>=3 and not stopped:
                await auto.stop('测试学习阶段停止');stopped=True
            await asyncio.sleep(.01)
        record=auto.status()['run'];assert record['status']=='cancelled',record['error']
        assert len(commands)>=3
        assert all(abs(c['delta_deg'])<=.5+1e-6 and c['speed_scale']<=.01 for c in commands[:3])
        assert {c['axis'] for c in commands[:3]}=={5,6,7}
        assert auto.motion.lease is None and auto.motion.power is None
        await auto.close();engine.close()
    asyncio.run(run())
