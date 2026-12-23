"""Real power-session logic with a fake SDK, and API integration on MOCK only."""
import copy
import json
import time
from types import SimpleNamespace

import pytest
from fastapi.testclient import TestClient

from robot_demo.server.app import create_app
from robot_demo.server.power_session import RetainedPowerSession
from robot_demo.server.settings import Settings
from robot_smoke.joint_control_core import PARTS, watchdog_groups, cleanup_watchdog_groups


class PowerRig:
    """Emulate additive servo groups, profile locking and uncertain RPC results."""
    def __init__(self, directory):
        self.owned = None; self.readonly = False; self.session_dir = directory
        self.watch = SimpleNamespace(poll=lambda: None)
        self.status = SimpleNamespace(powered_mask=0, robot_mode=3, profile=1, state=0, session_phase=0)
        self.q = {key: [0.]*(7 if key in ('l','r') else 3 if key=='h' else 5) for key in PARTS}
        self.calls = []; self.abort = False; self.fail_on = None; self.fail_off = None; self.fail_bridge = False
        self.backend = SimpleNamespace(check_abort=self.check_abort)
        self.session = RetainedPowerSession(self); self.session.configure('retain')
        self.original_mode = 3
    def check_abort(self):
        if self.abort: raise RuntimeError('lease expired / STOP')
    def healthy(self): self.check_abort(); return self.status
    def get(self, topic): return self.status
    def angles(self, part): return self.q[part].copy()
    def limits(self, part): return [-170.]*len(self.q[part]), [170.]*len(self.q[part])
    def require_motion_heartbeat(self):
        if self.fail_bridge: raise RuntimeError('bridge missing')
    def start_watchdog(self): self.session.write_watchdog()
    def stop(self): self.calls.append(('stop', {}))
    def renew_motion_heartbeat(self): self.calls.append(('heartbeat', {}))
    def call(self, name, typ, **kw):
        self.calls.append((name, kw.copy()))
        if name == 'set_robot_mode': self.status.robot_mode = kw['robot_mode']
        elif name == 'set_motion_profile':
            assert not self.status.powered_mask, 'emulate locked profiles after first power-on'
            self.status.profile = kw['profile']
        elif name == 'power_change':
            assert kw['group'] != 0, 'ALL must never be used'
            key = next(key for key, part in PARTS.items() if part.group == kw['group'])
            mask = PARTS[key].mask
            if kw['power_on']:
                record = json.loads((self.session_dir/'session.json').read_text())
                assert kw['group'] in watchdog_groups(record), 'watchdog must own group before the power RPC'
                self.status.powered_mask |= mask
                self.status.state = 1
                if self.fail_on == key: raise RuntimeError('power-on RPC timeout after energizing')
            else:
                if self.fail_off == key: raise RuntimeError('power-off RPC failed')
                self.status.powered_mask &= ~mask
                self.status.state = 1 if self.status.powered_mask else 0
        return SimpleNamespace(code=0)


@pytest.fixture
def rig(tmp_path): return PowerRig(tmp_path)


def test_actual_session_adds_both_arms_without_switching_off_or_rewriting_locked_profiles(rig):
    for key in ('l','r','l','h','b'): rig.session.power_on(key)
    assert rig.status.powered_mask == 15 and rig.session.parts == set(PARTS)
    writes = [(name, kw) for name, kw in rig.calls if name != 'heartbeat']
    assert [kw['group'] for name, kw in writes if name == 'power_change'] == [1,2,4,3]
    assert all(kw['power_on'] for name, kw in writes if name == 'power_change')
    assert [kw['robot_mode'] for name, kw in writes if name == 'set_robot_mode'] == [3]
    assert len([1 for name, kw in writes if name == 'set_motion_profile']) == 4
    assert json.loads((rig.session_dir/'session.json').read_text())['mask'] == 15
    rig.session.power_off()
    assert rig.status.powered_mask == 0 and rig.owned is None and not rig.session.parts
    assert watchdog_groups(json.loads((rig.session_dir/'session.json').read_text())) == []


def test_uncertain_second_power_request_cleans_every_potential_group(rig):
    rig.session.power_on('l'); rig.fail_on = 'r'
    with pytest.raises(RuntimeError, match='timeout'): rig.session.power_on('r')
    assert rig.status.powered_mask == 0 and rig.owned is None
    off = [kw['group'] for name, kw in rig.calls if name == 'power_change' and not kw['power_on']]
    assert off == [1,2]


def test_one_failed_poweroff_does_not_skip_other_groups_and_keeps_watchdog_ownership(rig):
    rig.session.power_on('l'); rig.session.power_on('r'); rig.fail_off = 'l'
    with pytest.raises(RuntimeError, match='左臂'): rig.session.power_off()
    assert rig.status.powered_mask == 1 and rig.session.parts == {'l'} and rig.owned == 'l'
    assert watchdog_groups(json.loads((rig.session_dir/'session.json').read_text())) == [1]
    rig.fail_off = None; rig.session.power_off()
    assert not rig.session.parts and rig.status.powered_mask == 0


@pytest.mark.parametrize('reason', ['outside_power','mode','profile','running','phase','bridge','limit'])
def test_bad_preconditions_never_energize_a_second_group(rig, reason):
    rig.session.power_on('l'); before = len(rig.calls)
    if reason == 'outside_power': rig.status.powered_mask |= 4
    if reason == 'mode': rig.status.robot_mode = 2
    if reason == 'profile': rig.status.profile = 5
    if reason == 'running': rig.status.state = 2
    if reason == 'phase': rig.status.session_phase = 1
    if reason == 'bridge': rig.fail_bridge = True
    if reason == 'limit': rig.q['r'][0] = 171
    with pytest.raises((RuntimeError,ValueError)): rig.session.power_on('r')
    assert not any(name == 'power_change' and kw['power_on'] for name, kw in rig.calls[before:])


def test_lease_lost_still_powers_off_all_our_groups_but_not_external_groups(rig):
    rig.session.power_on('l'); rig.session.power_on('r')
    rig.status.powered_mask |= 8; rig.abort = True
    rig.session.power_off()
    assert rig.status.powered_mask == 8
    assert [kw['group'] for name, kw in rig.calls if name == 'power_change' and not kw['power_on']] == [1,2]


@pytest.mark.parametrize('bad', ['mask','mode','profile','watchdog','hold','trajectory','lease'])
def test_retained_guard_rejects_changes_before_renewing_motion_heartbeat(rig, bad):
    rig.session.power_on('l'); rig.session.power_on('r')
    rig.session.hold_positions = {'r': rig.angles('r')}; rig.calls.clear()
    if bad == 'mask': rig.status.powered_mask = 1
    if bad == 'mode': rig.status.robot_mode = 2
    if bad == 'profile': rig.status.profile = 5
    if bad == 'watchdog': rig.watch = None
    if bad == 'hold': rig.q['r'][0] = .26
    if bad == 'trajectory': rig.q['l'][0] = 2
    if bad == 'lease': rig.abort = True
    with pytest.raises(RuntimeError): rig.session.guard('l', [0.]*7, [1.]*7)
    assert not rig.calls


def test_failed_exclusive_body_cleanup_is_retained_for_stop_and_watchdog(rig):
    rig.session.enabled = False; rig.owned = 'b'; rig.status.powered_mask = 4
    rig.status.robot_mode = 4; rig.status.state = 1
    rig.session.resume_after_exclusive(True)
    assert rig.session.enabled and rig.session.parts == {'b'}
    assert watchdog_groups(json.loads((rig.session_dir/'session.json').read_text())) == [3]
    rig.session.power_off()
    assert not rig.status.powered_mask and rig.owned is None


@pytest.mark.parametrize('record,groups', [
    ({'group':1,'mask':1},[1]), ({'group':None,'mask':0},[]),
    ({'groups':[1,2],'mask':3},[1,2]), ({'groups':[4,3,1,2],'mask':15},[1,2,3,4])])
def test_watchdog_understands_legacy_and_multiple_groups(record, groups): assert watchdog_groups(record) == groups


@pytest.mark.parametrize('record', [{'groups':[0]}, {'groups':[True]}, {'groups':'all'}, {'groups':[1,2],'mask':1}])
def test_watchdog_never_falls_back_to_all_groups(record):
    with pytest.raises(ValueError): watchdog_groups(record)


def test_real_watchdog_cleanup_continues_after_one_group_transport_exception():
    calls = []
    def request(name, typ, fields, attempt):
        calls.append((name,fields.copy(),attempt))
        if fields.get('group') == 1: raise RuntimeError('transport failed')
    errors = cleanup_watchdog_groups({'groups':[1,2],'mask':3},request)
    assert len(errors) == 2
    assert [fields['group'] for name,fields,attempt in calls if name == 'power_change'] == [1,2,1,2]
    assert len([name for name,fields,attempt in calls if name == 'stop_motion']) == 2


@pytest.fixture
def client():
    with TestClient(create_app(Settings(token='retained', lease_seconds=30)),
                    headers={'Authorization':'Bearer retained'}) as c: yield c


def lease(c, **extra):
    r = c.post('/api/control/lease', json={'automatic_power':True,'power_policy':'retain',**extra})
    assert r.status_code == 201, r.text
    return {'X-Control-Lease':r.json()['id']}


def wait(c, response):
    assert response.status_code == 202, response.text
    for _ in range(1000):
        job = c.get('/api/jobs/'+response.json()['id']).json()
        if job['status'] in ('succeeded','failed'): return job
        time.sleep(.01)
    pytest.fail('mock operation timeout')


def test_prepare_both_arms_is_power_only_and_single_jogs_keep_both_powered(client):
    backend = client.app.state.controller.backend; h = lease(client); before = copy.deepcopy(backend.parts)
    assert backend.owned is None
    prepared = wait(client, client.post('/api/control/prepare-arms', headers=h))
    assert prepared['status'] == 'succeeded' and prepared['result']['motion_sent'] is False
    assert backend.parts == before and backend.snapshot()['powered_mask'] == 3 and backend.mode == 3
    for part in ('l','r','l'):
        job = wait(client, client.post('/api/control/jog', headers=h, json={'part':part,'axis':7,'delta_deg':1.}))
        assert job['status'] == 'succeeded', job
        assert backend.snapshot()['powered_mask'] == 3
        state = client.get('/api/state').json()['control']
        assert set(state['owned_parts']) == {'l','r'} and state['owned_powered_mask'] == 3
    assert client.delete('/api/control/lease', headers=h).status_code == 202
    for _ in range(100):
        if not client.get('/api/state').json()['control']['stopping']: break
        time.sleep(.01)
    assert backend.owned is None and backend.snapshot()['powered_mask'] == 0


def test_additive_jog_reuses_power_when_returning_to_a_previously_used_arm(client, monkeypatch):
    backend = client.app.state.controller.backend; h = lease(client); calls = []
    on, off = backend.power_on, backend.power_off
    def power_on(part): calls.append(('on',part)); return on(part)
    def power_off(): calls.append(('off',None)); return off()
    monkeypatch.setattr(backend,'power_on',power_on); monkeypatch.setattr(backend,'power_off',power_off)
    for part, axis in [('l',7),('r',7),('l',7),('h',1),('r',7)]:
        assert wait(client,client.post('/api/control/jog',headers=h,json={'part':part,'axis':axis,'delta_deg':1.}))['status'] == 'succeeded'
    assert calls == [('on','l'),('on','r'),('on','h')]
    assert backend.snapshot()['powered_mask'] == 11


def test_prepare_validates_both_arms_before_any_power_request(client):
    backend = client.app.state.controller.backend; h = lease(client)
    backend.parts['r']['degrees'][0] = 171
    assert client.post('/api/control/prepare-arms',headers=h).status_code == 422
    assert not backend.owned_parts and backend.snapshot()['powered_mask'] == 0


def test_body_lift_releases_all_retained_groups_and_returns_to_same_policy(client):
    backend = client.app.state.controller.backend; h = lease(client)
    assert wait(client,client.post('/api/control/prepare-arms',headers=h))['status'] == 'succeeded'
    arms = {key:backend.parts[key]['degrees'].copy() for key in ('l','r')}
    job = wait(client,client.post('/api/control/lift',headers=h,json={'height_cm':1.}))
    assert job['status'] == 'succeeded', job
    assert not backend.owned_parts and not backend.snapshot()['powered_mask'] and backend.power_policy == 'retain'
    assert all(backend.parts[key]['degrees'] == arms[key] for key in arms)
    assert wait(client,client.post('/api/control/prepare-arms',headers=h))['status'] == 'succeeded'


def test_stop_during_jog_cleans_both_arms_without_queuing_other_motion(client):
    backend = client.app.state.controller.backend; h = lease(client)
    wait(client,client.post('/api/control/prepare-arms',headers=h))
    move = client.post('/api/control/jog',headers=h,json={'part':'l','axis':7,'delta_deg':2.})
    assert client.post('/api/control/jog',headers=h,json={'part':'r','axis':7,'delta_deg':1.}).status_code == 409
    client.post('/api/control/stop')
    assert wait(client,move)['status'] == 'failed'
    for _ in range(100):
        if not client.get('/api/state').json()['control']['stopping']: break
        time.sleep(.01)
    assert not backend.owned_parts and backend.snapshot()['powered_mask'] == 0
    assert backend.parts['r']['degrees'][6] == 0.


def test_retained_policy_requires_automatic_lease_and_legacy_lease_stays_single(client):
    assert client.post('/api/control/lease',json={'power_policy':'retain'}).status_code == 422
    h = lease(client,power_policy='switch')
    assert client.post('/api/control/prepare-arms',headers=h).status_code == 409


def test_expired_lease_cleans_every_retained_group(client):
    controller = client.app.state.controller; backend = controller.backend; h = lease(client)
    wait(client,client.post('/api/control/prepare-arms',headers=h))
    controller.deadline = time.monotonic()-1
    for _ in range(300):
        s = client.get('/api/state').json()
        if not s['control']['leased'] and not s['control']['stopping'] and not s['powered_mask']: break
        time.sleep(.01)
    assert not s['powered_mask'] and not backend.owned_parts


def test_endpoint_can_move_left_while_legacy_owned_part_is_right(client):
    backend = client.app.state.controller.backend; h = lease(client)
    wait(client,client.post('/api/control/prepare-arms',headers=h))
    assert backend.owned == 'r' and backend.owns('l')
    before = backend.parts['r']['degrees'].copy()
    response = client.post('/api/endpoint/preview',json={'part':'l','xyz_mm':[0,-10,0]})
    assert response.status_code == 200,response.text
    job = wait(client,client.post('/api/control/endpoint',headers=h,json={'plan_id':response.json()['id'],'confirmed':True}))
    assert job['status'] == 'succeeded',job
    assert backend.snapshot()['powered_mask'] == 3 and backend.parts['r']['degrees'] == before


def test_ready_pose_works_with_retained_dual_power_and_cleans_both_at_completion(client):
    backend = client.app.state.controller.backend; h = lease(client)
    for key in ('l','r'):
        backend.parts[key]['degrees'] = backend.arm_reset.config['targets_deg'][key].copy()
        backend.parts[key]['degrees'][6] = 2.
    wait(client,client.post('/api/control/prepare-arms',headers=h))
    plan = client.post('/api/arm-reset/preview',json={}).json()
    job = wait(client,client.post('/api/control/arm-reset',headers=h,json={'plan_id':plan['id'],'confirmed':True}))
    assert job['status'] == 'succeeded',job
    assert not backend.owned_parts and backend.snapshot()['powered_mask'] == 0
