"""Unified web ownership and operational diagnostics, MOCK only."""
import copy
import threading
import time
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from fastapi.testclient import TestClient

from robot_demo.server.app import create_app
from robot_demo.server.backends import depth_preview
from robot_demo.server.events import EventLog
from robot_demo.server.settings import Settings


@pytest.fixture
def client():
    with TestClient(create_app(Settings(token='console-tests',lease_seconds=30)),
                    headers={'Authorization':'Bearer console-tests'}) as c:yield c


def acquire(c,automatic=True):
    response=c.post('/api/control/lease',json={'owner':'console tests','automatic_power':automatic})
    assert response.status_code==201,response.text
    return {'X-Control-Lease':response.json()['id']}


def wait(c,response):
    assert response.status_code==202,response.text
    deadline=time.monotonic()+15
    while time.monotonic()<deadline:
        job=c.get('/api/jobs/'+response.json()['id']).json()
        if job['status'] in ('succeeded','failed'):return job
        time.sleep(.02)
    pytest.fail('mock operation timed out')


def jog(c,lease,part='l',axis=7,delta=1):
    return c.post('/api/control/jog',headers=lease,json={'part':part,'axis':axis,'delta_deg':delta})


def test_single_acquisition_can_switch_all_partitions(client):
    lease=acquire(client);backend=client.app.state.controller.backend
    assert backend.owned is None # acquire itself does not energize any partition
    before=copy.deepcopy(backend.parts)
    for part,axis,delta in [('l',7,1),('r',7,-1),('h',1,1),('b',4,1),('l',6,1)]:
        job=wait(client,jog(client,lease,part,axis,delta))
        assert job['status']=='succeeded',job
        assert backend.owned==part
        assert backend.parts[part]['degrees'][axis-1]==pytest.approx(before[part]['degrees'][axis-1]+delta)
    logs=client.get('/api/logs?limit=300').json()
    assert any(x['component']=='power' for x in logs['items'])
    assert any(x['message']=='自动切换：原分区下电' for x in logs['items'])
    assert all(lease['X-Control-Lease'] not in str(x) for x in logs['items'])


@pytest.mark.parametrize('part,axis',[('l',7),('r',7),('h',1),('b',4)])
def test_repeated_jog_reuses_powered_ready_partition(client,monkeypatch,part,axis):
    lease=acquire(client);backend=client.app.state.controller.backend
    calls=[];power_on=backend.power_on;power_off=backend.power_off
    def on(key):calls.append(('on',key));return power_on(key)
    def off():calls.append(('off',backend.owned));return power_off()
    monkeypatch.setattr(backend,'power_on',on);monkeypatch.setattr(backend,'power_off',off)
    initial=backend.parts[part]['degrees'][axis-1]
    for delta in [-1,-1,1]:
        job=wait(client,jog(client,lease,part,axis,delta))
        assert job['status']=='succeeded',job
        assert backend.snapshot()['state']==1 # vendor READY, not IDLE
        assert backend.snapshot()['session_phase']==0
        assert backend.owned==part
    assert backend.parts[part]['degrees'][axis-1]==pytest.approx(initial-1)
    assert calls==[('on',part)] # no redundant power cycling / lease reacquisition
    assert client.post('/api/control/heartbeat',headers=lease).status_code==200


def test_mock_reports_running_then_ready_and_idle(client):
    lease=acquire(client);backend=client.app.state.controller.backend
    response=jog(client,lease)
    for _ in range(100):
        if backend.snapshot()['state']==2:break
        time.sleep(.001)
    assert backend.snapshot()['state']==2
    assert wait(client,response)['status']=='succeeded'
    assert backend.snapshot()['state']==1
    assert wait(client,client.post('/api/control/power-off',headers=lease))['status']=='succeeded'
    assert backend.snapshot()['state']==0


@pytest.mark.parametrize('bad_state,phase',[(2,0),(3,0),(99,0),(1,1),(1,2),(1,None)])
def test_partition_preparation_rejects_running_fault_unknown_or_active_session(client,monkeypatch,bad_state,phase):
    lease=acquire(client);backend=client.app.state.controller.backend
    assert wait(client,jog(client,lease))['status']=='succeeded'
    original=backend.snapshot;before=copy.deepcopy(backend.parts)
    def bad():
        state=original();state.update(state=bad_state,session_phase=phase);return state
    monkeypatch.setattr(backend,'snapshot',bad)
    def forbidden(*args):pytest.fail('invalid state must not switch or power a partition')
    with monkeypatch.context() as patches:
        patches.setattr(backend,'power_off',forbidden);patches.setattr(backend,'power_on',forbidden)
        with pytest.raises(RuntimeError,match='禁止开始新动作'):
            client.app.state.controller._prepare_partition('r')
    assert backend.owned=='l' and backend.parts==before
    logs=client.get('/api/logs?limit=300').json()['items']
    detail=next(x['details'] for x in reversed(logs) if x['message']=='分区准备检查未通过')
    assert detail['state']==bad_state and detail['session_phase']==phase
    assert detail['part']=='l' and detail['target_part']=='r' and detail['powered_mask']==1


def test_partition_preparation_preserves_feedback_fault_detail(client,monkeypatch):
    acquire(client)
    backend=client.app.state.controller.backend;original=backend.snapshot
    def bad():
        state=original();state.update(healthy=False,error='反馈过期 2.1 秒');return state
    monkeypatch.setattr(backend,'snapshot',bad)
    with pytest.raises(RuntimeError,match='反馈过期 2.1 秒'):
        client.app.state.controller._prepare_partition('l')
    assert backend.owned is None


def test_old_clients_retain_manual_power_contract(client):
    lease=acquire(client,False)
    job=wait(client,jog(client,lease))
    assert job['status']=='failed' and client.app.state.controller.backend.owned is None


def test_invalid_target_does_not_switch_or_power_target(client,monkeypatch):
    lease=acquire(client);backend=client.app.state.controller.backend
    assert wait(client,jog(client,lease))['status']=='succeeded'
    backend.parts['h']['degrees'][0]=171
    original=copy.deepcopy(backend.parts)
    assert jog(client,lease,'h',1,1).status_code==422
    assert backend.owned=='l' and backend.parts==original


def test_unified_lift_releases_arm_then_powers_body_and_cleans_up(client):
    lease=acquire(client);backend=client.app.state.controller.backend
    assert wait(client,jog(client,lease))['status']=='succeeded'
    arm=copy.deepcopy(backend.parts['l'])
    job=wait(client,client.post('/api/control/lift',headers=lease,json={'height_cm':1}))
    assert job['status']=='succeeded',job
    assert backend.owned is None and backend.parts['l']==arm
    assert wait(client,jog(client,lease,'r'))['status']=='succeeded'


def test_unified_endpoint_executes_from_unpowered_arm(client):
    lease=acquire(client);backend=client.app.state.controller.backend
    response=client.post('/api/endpoint/preview',json={'part':'l','xyz_mm':[0,-2,0]})
    assert response.status_code==200,response.text
    plan=response.json()
    assert backend.owned is None
    job=wait(client,client.post('/api/control/endpoint',headers=lease,json={'plan_id':plan['id'],'confirmed':True}))
    assert job['status']=='succeeded' and job['result']['endpoint_verified'],job
    logs=client.get('/api/logs?limit=300').json()['items']
    assert any(x['component']=='ik' and '通过' in x['message'] for x in logs)
    assert any(x['component']=='motion' and '到位' in x['message'] for x in logs)


def test_external_power_is_not_taken_over(client,monkeypatch):
    lease=acquire(client);backend=client.app.state.controller.backend;original=backend.snapshot
    def foreign():
        state=original();state['powered_mask']=2;return state
    monkeypatch.setattr(backend,'snapshot',foreign)
    job=wait(client,jog(client,lease))
    assert job['status']=='failed' and '外部' in job['error']
    assert backend.owned is None and backend.parts['l']['degrees'][6]==0


def test_stop_during_partition_cleanup_prevents_later_power_on(client,monkeypatch):
    lease=acquire(client);backend=client.app.state.controller.backend
    assert wait(client,jog(client,lease))['status']=='succeeded'
    entered=threading.Event();release=threading.Event();off=backend.power_off
    def delayed_off():
        entered.set();release.wait(3);off()
    monkeypatch.setattr(backend,'power_off',delayed_off)
    response=jog(client,lease,'r')
    assert entered.wait(2)
    client.post('/api/control/stop');release.set()
    job=wait(client,response)
    assert job['status']=='failed' and backend.parts['r']['degrees'][6]==0
    assert backend.owned is None


def test_expiration_during_partition_cleanup_prevents_later_power_on(client,monkeypatch):
    lease=acquire(client);backend=client.app.state.controller.backend
    assert wait(client,jog(client,lease))['status']=='succeeded'
    off=backend.power_off
    def expire_then_off():
        off();backend.lease_deadline=0
    monkeypatch.setattr(backend,'power_off',expire_then_off)
    job=wait(client,jog(client,lease,'r'))
    assert job['status']=='failed' and backend.parts['r']['degrees'][6]==0
    assert backend.owned is None


def test_unconfirmed_power_off_never_powers_next_partition(client,monkeypatch):
    lease=acquire(client);backend=client.app.state.controller.backend
    assert wait(client,jog(client,lease))['status']=='succeeded'
    off=backend.power_off
    def failed_off():raise RuntimeError('下电反馈未确认')
    monkeypatch.setattr(backend,'power_off',failed_off)
    job=wait(client,jog(client,lease,'r'))
    assert job['status']=='failed' and '下电' in job['error']
    assert backend.parts['r']['degrees'][6]==0 and backend.owned=='l'
    assert any(x['component']=='power' and x['level']=='ERROR' for x in client.get('/api/logs?limit=300').json()['items'])
    monkeypatch.setattr(backend,'power_off',off);off()


def test_ik_failure_and_api_rejections_are_visible_but_read_protected(client):
    response=client.post('/api/endpoint/preview',json={'part':'l','xyz_mm':[9000,0,0]})
    assert response.status_code==422
    assert client.post('/api/control/jog',json={'part':'l','axis':1,'delta_deg':1}).status_code==409
    logs=client.get('/api/logs').json()
    assert any(x['level']=='ERROR' and x['component']=='ik' for x in logs['items'])
    assert any(x['level']=='WARN' and x['component']=='api' for x in logs['items'])
    assert client.get('/api/logs',headers={'Authorization':'Bearer wrong'}).status_code==401
    assert client.get('/api/logs?after=-1').status_code==422


def test_event_cursor_ring_throttle_and_thread_safety():
    log=EventLog(capacity=6)
    for i in range(10):log.add('INFO','test',str(i))
    data=log.read(after=1,limit=3)
    assert data['truncated'] and [x['id'] for x in data['items']]==[5,6,7]
    assert [x['id'] for x in log.read(after=data['cursor'])['items']]==[8,9,10]
    log.add('WARN','test','repeated',throttle=5);log.add('WARN','test','repeated',throttle=5)
    assert len([x for x in log.read()['items'] if x['message']=='repeated'])==1
    threads=[threading.Thread(target=lambda:log.add('INFO','test','thread')) for _ in range(8)]
    for t in threads:t.start()
    for t in threads:t.join()
    ids=[x['id'] for x in log.read()['items']]
    assert len(ids)==len(set(ids))==6 and ids==sorted(ids)


def test_backend_cookie_does_not_overwrite_other_backend_or_legacy(client):
    client.headers.pop('Authorization')
    client.cookies.set('inex_session_ros','unrelated-online-session')
    client.cookies.set('inex_session','unrelated-legacy-session')
    assert client.post('/api/session',json={'token':'console-tests'}).status_code==200
    assert client.cookies.get('inex_session_mock')=='console-tests'
    assert client.cookies.get('inex_session_ros')=='unrelated-online-session'
    assert client.cookies.get('inex_session')=='unrelated-legacy-session'
    assert client.get('/api/state').status_code==200
    with client.websocket_connect('/ws/state') as ws:assert ws.receive_json()['backend']=='mock'


def test_legacy_cookie_remains_valid_but_wrong_backend_cookie_is_not_accepted(client):
    client.headers.pop('Authorization')
    client.cookies.set('inex_session','console-tests')
    assert client.get('/api/state').status_code==200
    client.cookies.clear();client.cookies.set('inex_session_ros','console-tests')
    assert client.get('/api/state').status_code==401


def test_explicit_backend_cookie_does_not_fall_back_to_another_valid_credential(client):
    client.headers.pop('Authorization')
    client.cookies.set('inex_session','console-tests')
    client.cookies.set('inex_session_mock','invalid')
    assert client.get('/api/state').status_code==401


@pytest.mark.parametrize('encoding,endian',[('16UC1',False),('16UC1',True),('32FC1',False),('32FC1',True)])
def test_raw_depth_display_without_extrinsics_handles_padding_and_endian(encoding,endian):
    dtype=np.dtype(('>' if endian else '<')+('u2' if encoding=='16UC1' else 'f4'))
    data=np.array([[0,1000 if encoding=='16UC1' else 1.]],dtype=dtype)
    raw=data.tobytes()+b'\x00'*4
    msg=SimpleNamespace(width=2,height=1,step=len(raw),data=raw,encoding=encoding,is_bigendian=endian)
    image=depth_preview(msg)
    assert image.shape==(1,2,3) and not image[0,0].any()
    assert np.array_equal(image[0,1],cv2.applyColorMap(np.array([[85]],np.uint8),cv2.COLORMAP_TURBO)[0,0])
