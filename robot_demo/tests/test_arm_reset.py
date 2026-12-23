"""Ready-pose geometry, preflight and sequential power ownership; MOCK only."""
import copy
import math
import time
from pathlib import Path

import numpy as np
import pytest
import yaml
from fastapi.testclient import TestClient

from robot_demo.calibration.core import RobotModel
from robot_demo.server.app import create_app
from robot_demo.server.arm_reset import ArmReset
from robot_demo.server.endpoint import positions
from robot_demo.server.settings import Settings


@pytest.fixture
def client(monkeypatch):
    with TestClient(create_app(Settings(token='reset-tests', lease_seconds=30)),
                    headers={'Authorization': 'Bearer reset-tests'}) as c:
        backend = c.app.state.controller.backend
        # Keep the complete planner/guards/FK, speed up only simulated hardware.
        def move(segment, speed):
            backend.check_abort()
            assert backend.owned == segment['part']
            with backend.lock: backend.parts[segment['part']]['degrees'] = segment['target_deg'].copy()
        monkeypatch.setattr(backend, '_execute_endpoint', move)
        yield c


def preview(c, selection='both'):
    response = c.post('/api/arm-reset/preview', json={'selection': selection})
    assert response.status_code == 200, response.text
    return response.json()


def acquire(c, automatic=True):
    r = c.post('/api/control/lease', json={'automatic_power': automatic})
    assert r.status_code == 201, r.text
    return {'X-Control-Lease': r.json()['id']}


def execute(c, plan, lease):
    return c.post('/api/control/arm-reset', headers=lease, json={'plan_id': plan['id'], 'confirmed': True})


def wait(c, response):
    assert response.status_code == 202, response.text
    for _ in range(500):
        job = c.get('/api/jobs/'+response.json()['id']).json()
        if job['status'] in ('succeeded', 'failed'): return job
        time.sleep(.01)
    pytest.fail('mock ready-pose job timeout')


def test_preset_axes_match_photo_intent_on_both_urdfs(client):
    backend = client.app.state.controller.backend; reset = backend.arm_reset
    config = client.get('/api/arm-reset/preset').json()
    assert client.get('/api/config').json()['arm_reset_available']
    q = {name: 0. for name in reset.model.mapping}
    for part, prefix in [('l', 'left'), ('r', 'right')]:
        q.update({f'{prefix}_{i+1}': math.radians(v) for i, v in enumerate(config['targets_deg'][part])})
    # The user's original has a different shoulder spacing, with the same arm axes.
    original = Path('huaqin_20260924/urdf/huaqin_20260924.urdf')
    models = [reset.model, RobotModel(original, reset.model.groups)]
    for model in models:
        with pytest.MonkeyPatch.context() as patch:
            patch.setattr(reset, 'model', model)
            for part in ('l', 'r'):
                geometry = reset.geometry(q, part, 'body_link_5')
                assert geometry['upper_arm_axis'] == pytest.approx([0, 0, -1], abs=1e-9)
                assert geometry['forearm_axis'] == pytest.approx([1, 0, 0], abs=1e-9)
            l = reset.geometry(q, 'l', 'body_link_5')['points_mm']
            r = reset.geometry(q, 'r', 'body_link_5')['points_mm']
            assert np.array(l)[:, [0, 2]] == pytest.approx(np.array(r)[:, [0, 2]], abs=1e-6)
            assert np.array(l)[:, 1] == pytest.approx(-np.array(r)[:, 1], abs=1e-6)


@pytest.mark.parametrize('selection', ['l', 'r', 'both'])
def test_full_read_only_preflight_with_unchanged_single_segment_limits(client, selection):
    backend = client.app.state.controller.backend; before = copy.deepcopy(backend.parts)
    plan = preview(client, selection)
    assert backend.parts == before and backend.owned is None
    assert plan['segment_count'] > 1 and plan['collision_checked'] is False
    expected = positions(backend.snapshot())
    for stage in plan['stages']:
        for segment in stage['segments']:
            assert segment['start_positions_rad'] == pytest.approx(expected)
            assert max(abs(v) for v in segment['joint_delta_deg']) <= 5+1e-9
            assert segment['distance_mm'] <= 100
            path = np.array(segment['tcp_path_mm'])
            assert np.max(np.linalg.norm(path-path[0], axis=1)) <= 120
            for name, value in zip(backend.parts[stage['part']]['names'], segment['target_deg']):
                expected[name] = math.radians(value)
    assert plan['expected_final_positions_rad'] == pytest.approx(expected)


@pytest.mark.parametrize('selection', ['l', 'r', 'both'])
def test_one_job_executes_selected_arms_in_sequence_then_powers_off(client, monkeypatch, selection):
    backend = client.app.state.controller.backend; before = copy.deepcopy(backend.parts)
    grippers = copy.deepcopy(backend.grippers); calls = []
    power_on, power_off = backend.power_on, backend.power_off
    def on(part): calls.append(('on', part)); return power_on(part)
    def off(): calls.append(('off', backend.owned)); return power_off()
    monkeypatch.setattr(backend, 'power_on', on); monkeypatch.setattr(backend, 'power_off', off)
    lease = acquire(client); plan = preview(client, selection)
    job = wait(client, execute(client, plan, lease))
    assert job['status'] == 'succeeded', job
    selected = ['l', 'r'] if selection == 'both' else [selection]
    expected = [item for part in selected for item in [('on', part), ('off', part)]]
    assert calls == expected
    for part in before:
        if part in selected:
            assert backend.parts[part]['degrees'] == pytest.approx(backend.arm_reset.config['targets_deg'][part])
        else: assert backend.parts[part] == before[part]
    assert backend.grippers == grippers
    assert backend.owned is None and backend.snapshot()['powered_mask'] == 0
    assert job['result']['verified'] and job['result']['completed_segments'] == plan['segment_count']
    assert client.post('/api/control/heartbeat', headers=lease).status_code == 200
    state = client.get('/api/state').json()
    assert state['arm_reset_motion']['phase'] == 'verified'
    assert client.get('/api/arm-reset/last-report').json()['report']['verified']
    assert any(item['component'] == 'arm_reset' for item in client.get('/api/logs?limit=300').json()['items'])
    assert execute(client, plan, lease).status_code == 422 # consumed, never repeat a command silently


@pytest.mark.parametrize('change', ['start', 'expired', 'hardware_limit', 'wrong_names'])
def test_invalidated_preview_never_powers_or_moves(client, monkeypatch, change):
    backend = client.app.state.controller.backend; lease = acquire(client); plan = preview(client)
    if change == 'start': backend.parts['h']['degrees'][0] += 1
    if change == 'expired': backend.arm_reset.plans[plan['id']]['created_monotonic'] -= 46
    if change == 'hardware_limit': backend.parts['r']['upper_deg'][1] = 89
    if change == 'wrong_names': backend.parts['l']['names'].reverse()
    def forbidden(*args): pytest.fail('stale or invalid preview must not power/move')
    monkeypatch.setattr(backend, 'power_on', forbidden); monkeypatch.setattr(backend, '_execute_endpoint', forbidden)
    assert execute(client, plan, lease).status_code == 422
    assert backend.owned is None


def test_second_arm_invalid_target_rejects_whole_plan(client):
    backend = client.app.state.controller.backend
    backend.parts['r']['upper_deg'][1] = 89
    assert client.post('/api/arm-reset/preview', json={'selection': 'both'}).status_code == 422
    assert backend.owned is None and not backend.arm_reset.plans


@pytest.mark.parametrize('failure', ['stop', 'endpoint_missed', 'other_part_drift', 'native_rejection'])
def test_failure_cancels_remaining_segments_and_second_arm(client, monkeypatch, failure):
    backend = client.app.state.controller.backend; lease = acquire(client); plan = preview(client)
    calls = []; original = backend._execute_endpoint
    def move(segment, speed):
        calls.append(segment['part']); original(segment, speed)
        if failure == 'stop': backend.abort.set()
        if failure == 'endpoint_missed': backend.parts['l']['degrees'][3] -= 2
        if failure == 'other_part_drift': backend.parts['h']['degrees'][0] += 1
        if failure == 'native_rejection': raise RuntimeError('SDK collision alarm')
    monkeypatch.setattr(backend, '_execute_endpoint', move)
    job = wait(client, execute(client, plan, lease))
    assert job['status'] == 'failed' and calls == ['l']
    assert backend.owned is None and backend.snapshot()['powered_mask'] == 0
    assert job['result']['remaining_segments_cancelled'] > 0
    assert client.get('/api/state').json()['control']['leased'] is False


def test_noop_ready_pose_does_not_power_or_move(client, monkeypatch):
    backend = client.app.state.controller.backend; lease = acquire(client)
    for part in ('l', 'r'): backend.parts[part]['degrees'] = backend.arm_reset.config['targets_deg'][part].copy()
    def forbidden(*args): pytest.fail('already-ready arms must not move or power on')
    monkeypatch.setattr(backend, 'power_on', forbidden); monkeypatch.setattr(backend, '_execute_endpoint', forbidden)
    plan = preview(client)
    assert plan['segment_count'] == 0
    assert wait(client, execute(client, plan, lease))['status'] == 'succeeded'


@pytest.mark.parametrize('payload', [
    {'confirmed': False}, {'speed_scale': .021}, {'speed_scale': 0}, {'target_deg': [0]*7}, {'selection': 'h'}
])
def test_request_cannot_override_preset_or_bypass_confirmation(client, payload):
    plan = preview(client); lease = acquire(client)
    response = client.post('/api/control/arm-reset', headers=lease, json={'plan_id': plan['id'], 'confirmed': True, **payload})
    assert response.status_code == 422
    assert client.app.state.controller.backend.owned is None


def test_manual_lease_and_missing_lease_cannot_start_automatic_sequence(client):
    plan = preview(client)
    assert execute(client, plan, {}).status_code == 409
    lease = acquire(client, False)
    assert execute(client, plan, lease).status_code == 409
    assert client.app.state.controller.backend.owned is None


def test_model_mismatch_refuses_feature(client, monkeypatch):
    backend = client.app.state.controller.backend
    monkeypatch.setattr(backend.endpoint.model, 'urdf_sha256', 'wrong-model')
    with pytest.raises(ValueError, match='校验值'): ArmReset(backend)


def test_lower_service_step_limit_is_respected(client):
    backend = client.app.state.controller.backend; lease = acquire(client)
    backend.settings.max_step_deg = 1
    backend.parts['l']['degrees'] = backend.arm_reset.config['targets_deg']['l'].copy()
    backend.parts['l']['degrees'][6] = 5
    plan = preview(client, 'l')
    assert plan['max_segment_joint_deg'] == .8
    assert all(max(abs(v) for v in segment['joint_delta_deg']) <= .8+1e-9 for segment in plan['stages'][0]['segments'])
    assert wait(client, execute(client, plan, lease))['status'] == 'succeeded'


def test_execution_preflight_failure_cannot_return_previous_success_report(client):
    controller = client.app.state.controller; backend = controller.backend
    acquire(client); plan = preview(client)
    backend.last_arm_reset_report = {'phase': 'verified', 'plan_id': 'previous-job'}
    backend.arm_reset.plans[plan['id']]['created_monotonic'] -= 46
    with pytest.raises(ValueError, match='45 秒'):
        backend.arm_reset.execute(plan['id'], .01, controller._prepare_partition)
    assert backend.last_arm_reset_report is None and backend.owned is None
