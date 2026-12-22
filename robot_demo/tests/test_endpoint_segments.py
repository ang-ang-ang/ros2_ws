"""Sequential seeded IK and all-or-nothing preview, independent of real hardware."""
import copy
import math
import time

import numpy as np
import pytest
from fastapi.testclient import TestClient
from scipy.spatial.transform import Rotation

from robot_demo.calibration.core import homogeneous
from robot_demo.server.app import create_app
from robot_demo.server.endpoint import positions
from robot_demo.server.settings import Settings


@pytest.fixture
def rig(monkeypatch):
    with TestClient(create_app(Settings(token='segments',lease_seconds=30)),
                    headers={'Authorization':'Bearer segments'}) as client:
        backend=client.app.state.controller.backend
        original=backend.endpoint.model.fk
        def fk(q,mount):
            if mount!='left':return original(q,mount)
            values=[q[f'left_{i}'] for i in range(1,8)]
            return homogeneous(Rotation.from_euler('xyz',values[3:6]).as_matrix(),values[:3]), {}
        monkeypatch.setattr(backend.endpoint.model,'fk',fk)
        yield client,backend


def preview(client,**extra):
    response=client.post('/api/endpoint/preview',json={'part':'l','mode':'relative','xyz_mm':[300,0,0],**extra})
    assert response.status_code==200,response.text
    return response.json()


def wait(client,response):
    assert response.status_code==202,response.text
    for _ in range(300):
        job=client.get('/api/jobs/'+response.json()['id']).json()
        if job['status'] in ('succeeded','failed'):return job
        time.sleep(.01)
    pytest.fail('job timeout')


def execute(client,plan):
    lease={'X-Control-Lease':client.post('/api/control/lease',json={}).json()['id']}
    assert wait(client,client.post('/api/control/power-on',headers=lease,json={'part':'l'}))['status']=='succeeded'
    return wait(client,client.post('/api/control/endpoint',headers=lease,json={'plan_id':plan['id'],'confirmed':True}))


@pytest.mark.parametrize('distance,count',[(99.9,1),(100,1),(100.01,2),(200,2),(300,3)])
def test_distance_partition_and_each_joint_step(rig,distance,count):
    client,backend=rig;before=copy.deepcopy(backend.parts)
    plan=preview(client,xyz_mm=[distance,0,0])
    assert plan['segment_count']==count
    assert len(plan['tcp_path_mm'])==20*count+1
    assert plan['joint_delta_deg'][0]==pytest.approx(math.degrees(distance/1000),abs=.001)
    for index,segment in enumerate(plan['segments']):
        assert segment['distance_mm']<=100.0001
        assert max(abs(v) for v in segment['joint_delta_deg'])<=10.000001
        assert segment['start_deg']==pytest.approx(plan['start_deg'] if index==0 else plan['segments'][index-1]['target_deg'])
    assert backend.parts==before and backend.owned is None


def test_absolute_tool_diagonal_and_tcp_orientation_interpolation(rig):
    client,backend=rig
    delta=np.array([180.,240.,0.])
    relative=preview(client,xyz_mm=delta.tolist(),relative_frame='tool')
    absolute=preview(client,mode='absolute',xyz_mm=delta.tolist())
    assert absolute['target_deg']==pytest.approx(relative['target_deg'],abs=.001)
    assert relative['segment_count']==3
    plan=preview(client,xyz_mm=[0,300,0],tcp_offset_mm=[0,0,100],rpy_deg=[0,0,9])
    assert plan['segment_count']==3
    for i,segment in enumerate(plan['segments'],1):
        assert segment['target']['xyz_mm']==pytest.approx([0,100*i,100],abs=.001)
        assert segment['target']['rpy_deg']==pytest.approx([0,0,3*i],abs=.001)


def test_native_ik_seed_is_previous_solution(rig,monkeypatch):
    client,backend=rig;seeds=[]
    monkeypatch.setattr(backend,'native_fk',lambda part:backend.endpoint.model.fk(positions(backend.snapshot()),'left')[0],raising=False)
    def native(part,target,seed):
        seeds.append(seed.copy())
        return np.r_[target[:3,3],Rotation.from_matrix(target[:3,:3]).as_euler('xyz'),0.]
    monkeypatch.setattr(backend,'native_ik',native,raising=False)
    monkeypatch.setattr(backend.settings,'backend','ros')
    plan=preview(client)
    assert len(seeds)==3
    assert [seed[0] for seed in seeds]==pytest.approx([0,.1,.2])
    assert plan['target_deg'][0]>10  # Total is allowed; each actual command remains below 10°.


def test_joint_limit_refines_waypoints_instead_of_raising_cap(rig,monkeypatch):
    client,backend=rig
    monkeypatch.setattr(backend.settings,'max_step_deg',2.)
    plan=preview(client,xyz_mm=[100,0,0])
    assert plan['segment_count']==4
    assert all(max(abs(v) for v in s['joint_delta_deg'])<=2.000001 for s in plan['segments'])
    assert plan['max_segment_distance_mm']==100


def test_late_ik_failure_rejects_entire_preview_without_partial_motion(rig,monkeypatch):
    client,backend=rig;before=copy.deepcopy(backend.parts)
    original=backend.endpoint.model.fk
    def broken(q,mount):
        T,meta=original(q,mount)
        if mount=='left':T[0,3]=min(T[0,3],.15)
        return T,meta
    monkeypatch.setattr(backend.endpoint.model,'fk',broken)
    response=client.post('/api/endpoint/preview',json={'part':'l','mode':'relative','xyz_mm':[300,0,0]})
    assert response.status_code==422 and '第 2 段' in response.text
    assert not backend.endpoint.plans and backend.parts==before and backend.owned is None


def test_segments_execute_only_after_measured_previous_endpoint(rig,monkeypatch):
    client,backend=rig;plan=preview(client);sent=[]
    def move(segment,speed):
        index=segment['index']
        assert backend.last_endpoint_report['completed_segments']==index-1
        assert backend.parts['l']['degrees']==pytest.approx(segment['start_deg'],abs=.001)
        sent.append(index)
        backend.parts['l']['degrees']=segment['target_deg'].copy()
        return {'endpoint_verified':True}
    monkeypatch.setattr(backend,'_execute_endpoint',move)
    job=execute(client,plan)
    assert job['status']=='succeeded',job
    assert sent==[1,2,3]
    report=job['result']
    assert report['completed_segments']==3 and report['endpoint_verified']
    assert all(s['endpoint_verified'] for s in report['segments'])
    assert backend.owned=='l'
    assert client.get('/api/state').json()['endpoint_motion']['completed_segments']==3


@pytest.mark.parametrize('failure',['not_reached','stop','expired','foreign_move','joint_drift'])
def test_failure_cancels_all_remaining_segments_and_powers_off(rig,monkeypatch,failure):
    client,backend=rig;plan=preview(client);sent=[]
    def move(segment,speed):
        sent.append(segment['index'])
        if failure!='not_reached':backend.parts['l']['degrees']=segment['target_deg'].copy()
        if failure=='stop':backend.abort.set()
        if failure=='expired':backend.lease_deadline=0.
        if failure=='foreign_move':backend.parts['h']['degrees'][0]+=.4
        if failure=='joint_drift':backend.parts['l']['degrees'][0]+=.25
    monkeypatch.setattr(backend,'_execute_endpoint',move)
    job=execute(client,plan)
    assert job['status']=='failed',job
    assert sent==[1] and backend.owned is None
    assert not job['result']['endpoint_verified']
    assert job['result']['remaining_segments_cancelled']>=2
    assert client.get('/api/endpoint/last-report').json()['report']['error']


def test_ik_only_is_not_split_or_executable(rig):
    client,backend=rig
    plan=preview(client,xyz_mm=[400,0,0],ik_only=True)
    assert plan['segment_count']==1 and not plan['executable']
    with pytest.raises(ValueError,match='仅测试 IK'):backend.endpoint.validate(plan['id'])
