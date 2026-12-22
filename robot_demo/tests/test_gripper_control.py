import time

import pytest
from fastapi.testclient import TestClient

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
        if job['status'] in ('succeeded', 'failed'): return job
        time.sleep(.02)
    pytest.fail('job did not complete')


def acquire(client):
    response = client.post('/api/control/lease', json={'owner': 'pytest'})
    assert response.status_code == 201, response.text
    return {'X-Control-Lease': response.json()['id']}


def test_gripper_requires_lease(client):
    assert client.post('/api/control/gripper', json={'part': 'gl', 'opening': 50}).status_code == 409


def test_gripper_invalid_inputs_rejected(client):
    lease = acquire(client)
    for body in [dict(part='gl', opening=-0.1), dict(part='gl', opening=100.1),
                 dict(part='l', opening=50), dict(part='x', opening=50),
                 dict(part='gl', opening=True), dict(part='gl')]:
        assert client.post('/api/control/gripper', headers=lease, json=body).status_code == 422, body
    for number in ('NaN', 'Infinity', '-Infinity'):
        response = client.post('/api/control/gripper', headers={**lease, 'Content-Type': 'application/json'},
                               content='{"part":"gl","opening":'+number+'}')
        assert response.status_code == 422, response.text


def test_gripper_open_without_powering_arm(client):
    lease = acquire(client)
    backend = client.app.state.controller.backend
    assert backend.grippers == {'l': 100.0, 'r': 100.0}
    job = wait_job(client, client.post('/api/control/gripper', headers=lease, json={'part': 'gl', 'opening': 30}))
    assert job['status'] == 'succeeded', job
    assert job['result'] == {'side': 'l', 'opening': 30.0, 'initialized': True, 'simulated': True}
    assert backend.grippers['l'] == 30.0
    assert backend.grippers['r'] == 100.0
    state = backend.snapshot()
    assert state['grippers']['l']['opening'] == 30.0
    assert state['grippers']['r']['opening'] == 100.0


def test_gripper_left_and_right_independent(client):
    lease = acquire(client)
    for part, side in (('gl', 'l'), ('gr', 'r')):
        job = wait_job(client, client.post('/api/control/gripper', headers=lease,
                                           json={'part': part, 'opening': 0 if side == 'l' else 70}))
        assert job['status'] == 'succeeded', job
    backend = client.app.state.controller.backend
    assert backend.grippers['l'] == 0.0
    assert backend.grippers['r'] == 70.0


def test_gripper_rejected_while_busy(client):
    lease = acquire(client)
    client.post('/api/control/power-on', headers=lease, json={'part': 'l'})
    running = client.post('/api/control/jog', headers=lease, json={'part': 'l', 'axis': 1, 'delta_deg': 1.0})
    assert client.post('/api/control/gripper', headers=lease, json={'part': 'gl', 'opening': 50}).status_code == 409
    assert wait_job(client, running)['status'] == 'succeeded'
