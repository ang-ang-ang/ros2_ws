import copy
import time
from collections import deque

import numpy as np
import pytest
from fastapi.testclient import TestClient

from robot_demo.server.app import create_app
from robot_demo.server.settings import Settings
from robot_demo.server.perception import align_depth, pick_xyz, append_joint_sample
from robot_demo.calibration.core import stationary_joint_sample


def test_fast_driver_feedback_keeps_full_stationary_window():
    history=deque(maxlen=100)
    for i in range(2000):append_joint_sample(history,10+i*.001,{'head_1':0.},100+i*.001)
    assert history[-1]['stamp']-history[0]['stamp']>.75
    _,quality=stationary_joint_sample(list(history),11.98)
    assert quality['window_seconds']>.35


def info(width=5,height=5,cx=2,cy=2):
    return {'width':width,'height':height,'k':[100.,0,cx,0,100.,cy,0,0,1.],
            'd':[0.]*5,'distortion_model':'plumb_bob'}


def test_depth_registration_uses_both_optical_centers_and_baseline():
    depth=np.zeros((3,3),np.float32);depth[1,1]=1.
    T=np.eye(4);T[0,3]=.01
    aligned=align_depth(depth,info(3,3,1,1),info(),T)
    assert aligned[2,3]==pytest.approx(1)
    assert aligned[1,1]==0  # Copying the same raw pixel would be incorrect.
    xyz,_=pick_xyz(aligned,info(),3,2)
    assert xyz==pytest.approx([.01,0,1])


def test_registration_z_buffer_keeps_front_surface_and_empty_depth_stays_invalid():
    ci=info(1,1,0,0);ci['k']=[.01,0,0,0,.01,0,0,0,1]
    depth=np.array([[1.,.5]],np.float32)
    assert align_depth(depth,info(2,1,0,0),ci,np.eye(4))[0,0]==pytest.approx(.5)
    aligned=align_depth(np.zeros((5,5)),info(),info(),np.eye(4))
    with pytest.raises(ValueError,match='无有效深度'):pick_xyz(aligned,info(),2,2)


def test_hole_fill_requires_consistent_surface_and_never_crosses_depth_edge():
    depth=np.ones((5,5),np.float32);depth[2,2]=0
    xyz,quality=pick_xyz(depth,info(),2,2)
    assert xyz==pytest.approx([0,0,1]) and quality['method']=='consistent_5x5_median'
    depth[:2,:]=2
    with pytest.raises(ValueError,match='深度边缘'):pick_xyz(depth,info(),2,2)
    with pytest.raises(ValueError,match='范围'):pick_xyz(depth,info(),5,2)


@pytest.fixture
def client():
    with TestClient(create_app(Settings(token='spatial-test',lease_seconds=30)),headers={'Authorization':'Bearer spatial-test'}) as c:yield c


def wait(c,r):
    assert r.status_code==202,r.text
    for _ in range(200):
        job=c.get('/api/jobs/'+r.json()['id']).json()
        if job['status'] in ('succeeded','failed'):return job
        time.sleep(.02)
    pytest.fail('job timeout')


def test_rgbd_snapshot_point_and_base_transform_are_bound_to_saved_frame(client):
    b=client.app.state.controller.backend;before=copy.deepcopy(b.parts)
    frame=client.get('/api/perception/head/frame').json()
    result=client.post('/api/perception/head/point',json={'frame_id':frame['frame_id'],'u':320,'v':240})
    assert result.status_code==200,result.text
    r=result.json();expected=np.asarray(r['B_T_C'])@np.r_[r['camera_xyz_m'],1]
    assert r['base_xyz_m']==pytest.approx(expected[:3])
    assert r['kinematics']['joint_signs']['head_joint_3']==-1
    assert r['backend']=='mock' and frame['rgb'].startswith('data:image/jpeg')
    assert b.parts==before and b.owned is None
    b.perception.cache[frame['frame_id']]['at']-=11
    assert client.post('/api/perception/head/point',json={'frame_id':frame['frame_id'],'u':320,'v':240}).status_code==422


def preview(c,**extra):
    r=c.post('/api/endpoint/preview',json={'part':'l','mode':'relative','xyz_mm':[0,-1,0],**extra})
    assert r.status_code==200,r.text
    return r.json()


def test_endpoint_preview_tcp_offset_absolute_and_relative_base_are_consistent(client):
    b=client.app.state.controller.backend;before=copy.deepcopy(b.parts)
    p=preview(client,tcp_offset_mm=[0,0,100])
    assert np.array(p['target']['xyz_mm'])-p['current']['xyz_mm']==pytest.approx([0,-1,0],abs=.001)
    assert np.linalg.norm(np.array(p['current']['xyz_mm'])-p['current']['flange_xyz_mm'])==pytest.approx(100)
    absolute=preview(client,mode='absolute',xyz_mm=p['target']['xyz_mm'],tcp_offset_mm=[0,0,100])
    assert absolute['target_deg']==pytest.approx(p['target_deg'],abs=.001)
    assert len(p['tcp_path_mm'])==21 and p['collision_checked'] is False
    assert b.parts==before and b.owned is None


def test_ik_only_never_produces_an_executable_plan(client):
    p=preview(client,ik_only=True)
    assert p['ik_only'] and not p['executable']
    with pytest.raises(ValueError,match='仅测试 IK'):client.app.state.controller.backend.endpoint.validate(p['id'])


def test_execute_requires_lease_power_confirmation_and_measures_actual_endpoint(client):
    b=client.app.state.controller.backend;before=copy.deepcopy(b.parts)
    p=preview(client)
    request={'plan_id':p['id'],'confirmed':True}
    assert client.post('/api/control/endpoint',json=request).status_code==409
    lease={'X-Control-Lease':client.post('/api/control/lease',json={}).json()['id']}
    assert client.post('/api/control/endpoint',headers=lease,json=request).status_code==409
    assert client.post('/api/control/endpoint',headers=lease,json={**request,'confirmed':False}).status_code==422
    assert wait(client,client.post('/api/control/power-on',headers=lease,json={'part':'l'}))['status']=='succeeded'
    job=wait(client,client.post('/api/control/endpoint',headers=lease,json=request))
    assert job['status']=='succeeded',job
    assert job['result']['endpoint_verified'] and job['result']['position_error_mm']<1
    for key in ('r','h','b'):assert b.parts[key]==before[key]
    assert client.post('/api/control/endpoint',headers=lease,json=request).status_code==422


def test_stale_start_expiry_limits_and_bad_input_prevent_motion(client):
    b=client.app.state.controller.backend;p=preview(client)
    b.parts['h']['degrees'][0]+=.3
    with pytest.raises(ValueError,match='姿态变化'):b.endpoint.validate(p['id'])
    p=preview(client);b.endpoint.plans[p['id']]['created_monotonic']-=46
    with pytest.raises(ValueError,match='45 秒'):b.endpoint.validate(p['id'])
    for extra in ({'xyz_mm':[301,0,0]},{'rpy_deg':[0,0,180]},{'tcp_offset_mm':[0,0,501]}):
        assert client.post('/api/endpoint/preview',json={'part':'l','xyz_mm':[0,0,0],**extra}).status_code==422
    assert client.post('/api/endpoint/preview',json={'part':'b','xyz_mm':[0,0,0]}).status_code==422
    assert client.post('/api/endpoint/preview',json={'part':'l','xyz_mm':[True,0,0]}).status_code==422
    assert b.owned is None


@pytest.mark.parametrize('mode,frame,delta',[('relative','base',[300,0,0]),('relative','tool',[0,0,300]),
    ('relative','base',[0,100.1,0]),('relative','base',[0,0,299.9]),('absolute','base',[300,0,0])])
def test_30cm_boundary_reaches_ik_but_over_limit_rejected_before_ik(client,monkeypatch,mode,frame,delta):
    backend=client.app.state.controller.backend;planner=backend.endpoint
    state,T,current=planner.measured('l')
    monkeypatch.setattr(planner,'measured',lambda *a:(state,T,current))
    monkeypatch.setattr(backend.settings,'backend','ros')
    called=[]
    def solve(*args):
        called.append(True)
        raise RuntimeError('test IK reached')
    monkeypatch.setattr(backend,'native_ik',solve,raising=False)
    xyz=np.array(delta,dtype=float)
    if mode=='absolute':xyz+=np.array(current['xyz_mm'])
    with pytest.raises(ValueError,match='IK reached'):planner.preview('l',mode,xyz.tolist(),frame,[0,0,0])
    assert len(called)==1
    with pytest.raises(ValueError,match='超过 300 mm'):planner.preview('l','relative',[300.001,0,0],'base',[0,0,0])
    assert len(called)==1 and backend.owned is None


def test_endpoint_limit_is_published_for_clients(client):
    config=client.get('/api/config').json()
    assert config['endpoint_max_distance_mm']==100
    assert config['endpoint_max_path_excursion_mm']==120
    assert config['endpoint_max_request_distance_mm']==300
    assert config['endpoint_max_segments']==64


def test_stop_cancels_endpoint_and_preserves_failure_report(client):
    p=preview(client);lease={'X-Control-Lease':client.post('/api/control/lease',json={}).json()['id']}
    wait(client,client.post('/api/control/power-on',headers=lease,json={'part':'l'}))
    response=client.post('/api/control/endpoint',headers=lease,json={'plan_id':p['id'],'confirmed':True})
    time.sleep(.15);client.post('/api/control/stop')
    job=wait(client,response)
    assert job['status']=='failed' and not job['result']['endpoint_verified']
    assert client.app.state.controller.backend.owned is None
    assert client.get('/api/endpoint/last-report').json()['report']['error']
