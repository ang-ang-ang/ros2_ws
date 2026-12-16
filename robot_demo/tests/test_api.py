import time

import pytest
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect

from robot_demo.server.app import create_app
from robot_demo.server.backends import MockBackend
from robot_demo.server.settings import Settings


@pytest.fixture
def client():
    app = create_app(Settings(token='test-key', lease_seconds=2, max_step_deg=2))
    with TestClient(app) as client:
        client.headers['Authorization'] = 'Bearer test-key'
        yield client


def wait_job(client, response):
    assert response.status_code == 202, response.text
    job = response.json()
    for _ in range(1000):
        job = client.get('/api/jobs/'+job['id']).json()
        if job['status'] in ('succeeded','failed'): return job
        time.sleep(.02)
    pytest.fail('job did not complete')


def acquire(client):
    response = client.post('/api/control/lease',json={'owner':'pytest'})
    assert response.status_code == 201, response.text
    return {'X-Control-Lease': response.json()['id']}


def power(client, lease, part='l'):
    job = wait_job(client, client.post('/api/control/power-on',headers=lease,json={'part':part}))
    assert job['status'] == 'succeeded',job


def test_auth_origin_and_websocket_gate(client):
    assert client.get('/api/state',headers={'Authorization':'Bearer invalid'}).status_code == 401
    assert client.post('/api/session',headers={'Origin':'http://evil.example'},json={'token':'test-key'}).status_code == 403
    assert client.post('/api/session',json={'token':'错误密钥'}).status_code == 401
    with pytest.raises(WebSocketDisconnect):
        with client.websocket_connect('/ws/state',headers={'Authorization':'Bearer wrong'}): pass
    with client.websocket_connect('/ws/state') as ws:
        state=ws.receive_json()
        assert state['type']=='state'
        assert sum(p['dof'] for p in state['parts'].values())==22
        assert state['powered_mask']==0


def test_reading_and_login_do_not_acquire_or_power(client):
    assert client.post('/api/session',json={'token':'test-key'}).status_code==200
    state=client.get('/api/state').json()
    assert not state['control']['leased']
    assert state['powered_mask']==0
    assert client.post('/api/control/power-on',json={'part':'l'}).status_code==409


def test_only_one_controller_and_no_lease_in_state(client):
    lease=acquire(client)
    assert client.post('/api/control/lease',json={}).status_code==409
    assert lease['X-Control-Lease'] not in client.get('/api/state').text
    assert client.post('/api/control/heartbeat',headers={'X-Control-Lease':'bad'}).status_code==409


@pytest.mark.parametrize('part,axis',[('l',7),('r',7),('b',5),('h',3)])
def test_jog_each_partition_updates_only_requested_axis(client,part,axis):
    lease=acquire(client); power(client,lease,part)
    before=client.app.state.controller.backend.snapshot()['parts']
    response=client.post('/api/control/jog',headers=lease,json={'part':part,'axis':axis,'delta_deg':.5})
    job=wait_job(client,response)
    assert job['status']=='succeeded',job
    after=client.app.state.controller.backend.snapshot()['parts']
    for key,p in before.items():
        for i,q in enumerate(p['degrees']):
            assert after[key]['degrees'][i]==pytest.approx(q+(.5 if key==part and i==axis-1 else 0))


def test_padding_axes_and_invalid_numeric_inputs_rejected(client):
    lease=acquire(client)
    for body in [dict(part='h',axis=4,delta_deg=.1),dict(part='b',axis=6,delta_deg=.1),
                 dict(part='l',axis=True,delta_deg=.1),dict(part='l',axis=1,delta_deg=3.),
                 dict(part='l',axis=1,delta_deg=.1,speed_scale=.5),dict(part='l',axis=1,delta_deg=0.)]:
        assert client.post('/api/control/jog',headers=lease,json=body).status_code==422
    for number in ('NaN','Infinity','-Infinity'):
        response=client.post('/api/control/jog',headers={**lease,'Content-Type':'application/json'},content='{"part":"l","axis":1,"delta_deg":'+number+'}')
        assert response.status_code==422,response.text
    assert client.app.state.controller.backend.owned is None


def test_concurrent_click_is_rejected_without_queue(client):
    lease=acquire(client);power(client,lease)
    first=client.post('/api/control/jog',headers=lease,json={'part':'l','axis':1,'delta_deg':1.})
    second=client.post('/api/control/jog',headers=lease,json={'part':'l','axis':1,'delta_deg':1.})
    assert second.status_code==409
    assert wait_job(client,first)['status']=='succeeded'
    assert client.app.state.controller.backend.parts['l']['degrees'][0]==pytest.approx(1.)


def test_stop_interrupts_motion_and_clears_power_and_lease(client):
    lease=acquire(client);power(client,lease)
    running=client.post('/api/control/jog',headers=lease,json={'part':'l','axis':1,'delta_deg':2.})
    time.sleep(.05)
    assert client.post('/api/control/stop').status_code==202
    assert wait_job(client,running)['status']=='failed'
    for _ in range(100):
        state=client.get('/api/state').json()
        if not state['control']['stopping'] and state['powered_mask']==0:break
        time.sleep(.02)
    assert not state['control']['leased']
    assert state['powered_mask']==0
    q=client.app.state.controller.backend.parts['l']['degrees'][0]
    assert q<2.
    time.sleep(.1)
    assert client.app.state.controller.backend.parts['l']['degrees'][0]==q


def test_heartbeat_loss_powers_off_and_allows_new_owner(client):
    lease=acquire(client);power(client,lease)
    deadline=time.monotonic()+4
    while time.monotonic()<deadline:
        state=client.get('/api/state').json()
        if not state['control']['leased'] and state['powered_mask']==0 and not state['control']['stopping']:break
        time.sleep(.05)
    assert state['powered_mask']==0
    assert not state['control']['leased']
    assert client.post('/api/control/heartbeat',headers=lease).status_code==409
    acquire(client)


def test_crossing_limit_fails_job_and_powers_down(client):
    lease=acquire(client);power(client,lease,'b')
    backend=client.app.state.controller.backend
    backend.parts['b']['degrees'][0]=-.1
    job=wait_job(client,client.post('/api/control/jog',headers=lease,json={'part':'b','axis':1,'delta_deg':1.}))
    assert job['status']=='failed'
    assert backend.owned is None
    assert backend.parts['b']['degrees'][0]==-.1
    assert client.post('/api/control/heartbeat',headers=lease).status_code==409


def test_three_fresh_jpeg_stream_sources(client):
    for camera in ('head','wrist_a','wrist_b'):
        for _ in range(50):
            response=client.get(f'/api/cameras/{camera}/snapshot.jpg')
            if response.status_code==200:break
            time.sleep(.02)
        assert response.status_code==200
        assert response.headers['content-type']=='image/jpeg'
        assert response.content[:2]==b'\xff\xd8'
    assert client.get('/api/cameras/unknown/snapshot.jpg').status_code==404


def test_readonly_server_refuses_control():
    app=create_app(Settings(token='test-key',read_only=True))
    with TestClient(app,headers={'Authorization':'Bearer test-key'}) as client:
        assert client.get('/api/state').status_code==200
        assert client.post('/api/control/lease',json={}).status_code==403
        assert client.post('/api/control/power-on',json={'part':'l'}).status_code==403
        assert client.app.state.controller.backend.owned is None
