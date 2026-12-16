import copy
import time

import pytest
from fastapi.testclient import TestClient

from robot_demo.server.app import create_app
from robot_demo.server.settings import Settings


@pytest.fixture
def client():
    with TestClient(create_app(Settings(token='lift-test',lease_seconds=30)),headers={'Authorization':'Bearer lift-test'}) as client:
        yield client


def acquire(client):
    r=client.post('/api/control/lease',json={'owner':'lift test'})
    assert r.status_code==201,r.text
    return {'X-Control-Lease':r.json()['id']}


def wait(client,response):
    assert response.status_code==202,response.text
    for _ in range(1000):
        job=client.get('/api/jobs/'+response.json()['id']).json()
        if job['status'] in ('succeeded','failed'):return job
        time.sleep(.02)
    pytest.fail('lift did not finish')


@pytest.mark.parametrize('height,segments',[(1,1),(10,2),(30,6)])
def test_full_preview_never_powers_or_changes_joints(client,height,segments):
    b=client.app.state.controller.backend
    original=copy.deepcopy(b.parts)
    r=client.post('/api/waist/preview',json={'height_cm':height})
    assert r.status_code==200,r.text
    assert r.json()['segment_count']==segments
    assert r.json()['max_segment_cm']<=5+1e-8
    assert r.json()['executable']
    assert b.owned is None and b.parts==original


def test_default_ten_degree_jog_is_accepted(client):
    lease=acquire(client)
    assert wait(client,client.post('/api/control/power-on',headers=lease,json={'part':'l'}))['status']=='succeeded'
    assert wait(client,client.post('/api/control/jog',headers=lease,json={'part':'l','axis':7,'delta_deg':10}))['status']=='succeeded'
    assert client.app.state.controller.backend.parts['l']['degrees'][6]==pytest.approx(10)
    assert client.post('/api/control/jog',headers=lease,json={'part':'l','axis':7,'delta_deg':10.1}).status_code==422


def test_30cm_execution_holds_j4_j5_and_arms_and_cleans_body_only(client):
    b=client.app.state.controller.backend
    before=copy.deepcopy(b.parts)
    initial=b.waist.model.fk(before['b']['degrees'])
    lease=acquire(client)
    job=wait(client,client.post('/api/control/lift',headers=lease,json={'height_cm':30}))
    assert job['status']=='succeeded',job
    assert job['result']['segment_count']==6
    final=b.waist.model.fk(b.parts['b']['degrees'])
    assert final[2][3]-initial[2][3]==pytest.approx(.30,abs=1e-4)
    assert b.parts['b']['degrees'][3:]==before['b']['degrees'][3:]
    for key in ('l','r','h'):assert b.parts[key]==before[key]
    assert b.owned is None
    assert b.waist.report['motions'] and len(b.waist.report['motions'])==6


def test_later_unreachable_path_rejects_entire_request_without_prefix(client):
    b=client.app.state.controller.backend
    lease=acquire(client)
    assert wait(client,client.post('/api/control/lift',headers=lease,json={'height_cm':10}))['status']=='succeeded'
    before=copy.deepcopy(b.parts)
    job=wait(client,client.post('/api/control/lift',headers=lease,json={'height_cm':30}))
    assert job['status']=='failed'
    assert b.parts==before and b.owned is None
    assert client.post('/api/control/heartbeat',headers=lease).status_code==409


def test_stop_after_first_segment_cancels_remaining_height(client):
    b=client.app.state.controller.backend
    lease=acquire(client)
    response=client.post('/api/control/lift',headers=lease,json={'height_cm':30})
    deadline=time.monotonic()+10
    while time.monotonic()<deadline:
        if b.waist.active and b.waist.report['motions']:break
        time.sleep(.01)
    else:pytest.fail('no first segment')
    assert client.post('/api/control/stop').status_code==202
    assert wait(client,response)['status']=='failed'
    assert b.owned is None
    assert b.waist.last_lift_cm<30
    q=b.parts['b']['degrees'].copy()
    time.sleep(.1)
    assert b.parts['b']['degrees']==q


def test_limits_lease_and_partition_conflicts(client):
    for height in (0, .9, 31, True):
        assert client.post('/api/waist/preview',json={'height_cm':height}).status_code==422
        assert client.post('/api/control/lift',json={'height_cm':height}).status_code==422
    assert client.post('/api/control/lift',json={'height_cm':5}).status_code==409
    lease=acquire(client)
    assert wait(client,client.post('/api/control/power-on',headers=lease,json={'part':'r'}))['status']=='succeeded'
    assert client.post('/api/control/lift',headers=lease,json={'height_cm':5}).status_code==409
    assert client.post('/api/control/lift',headers=lease,json={'height_cm':5,'speed_scale':.03}).status_code==422


def test_parked_out_of_limits_is_not_automatically_recovered(client):
    b=client.app.state.controller.backend
    b.parts['b']['degrees']=[1.333,3.183,-8.795,1.495,.066]
    before=copy.deepcopy(b.parts)
    r=client.post('/api/waist/preview',json={'height_cm':5})
    assert r.status_code==422 and '停靠' in r.text
    assert b.parts==before and b.owned is None


def test_unverified_endpoint_is_not_counted_as_a_completed_segment(client):
    b=client.app.state.controller.backend
    b.waist.report={'height_cm':5,'trajectory_checks':{'segment_count':1},
                    'motions':[{'maximum_joint_error_deg':8.2,'measured_lift_m':.0018,
                                'endpoint_verified':False,'phase':'waiting_feedback'}]}
    assert b.waist.state(b.parts['b']['degrees'])['completed_segments']==0
    b.waist.report['motions'][0]['endpoint_verified']=True
    assert b.waist.state(b.parts['b']['degrees'])['completed_segments']==1


def test_last_report_retains_measurements_after_a_stopped_lift(client):
    b=client.app.state.controller.backend
    assert client.get('/api/waist/last-report').json()=={'available':False,'report':None}
    lease=acquire(client)
    response=client.post('/api/control/lift',headers=lease,json={'height_cm':30})
    deadline=time.monotonic()+10
    while time.monotonic()<deadline:
        if b.waist.active and b.waist.report['motions']:break
        time.sleep(.01)
    else:pytest.fail('no active lift')
    client.post('/api/control/stop')
    job=wait(client,response)
    assert job['status']=='failed'
    assert job['result']['height_cm']==30
    diagnostic=client.get('/api/waist/last-report').json()
    assert diagnostic['available']
    assert diagnostic['report']['height_cm']==30
