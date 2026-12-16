"""Regress the native 1500 ms watchdog that stopped the physical lift."""
from types import SimpleNamespace

import pytest

from robot_smoke.manual_joint_control import Robot
from robot_smoke.raise_waist import LiftRobot


class Rig(Robot):
    def __init__(self):
        self.readonly = False
        self.owned = 'b'
        self.motion_keepalive = False
        self.last_motion_heartbeat = 0.
        self.calls = []
        self.fault = None
        self.watch = SimpleNamespace(poll=lambda: None)
        self.status = SimpleNamespace(powered_mask=4, robot_mode=4, profile=1)
    def healthy(self):
        if self.fault: raise RuntimeError(self.fault)
        return self.status
    def call(self, name, typ, **kwargs):
        self.calls.append((name, typ, kwargs))
        return SimpleNamespace(code=0)


def test_guard_renews_at_200ms_only_during_owned_motion(monkeypatch):
    now = [100.]
    monkeypatch.setattr('robot_smoke.manual_joint_control.time.monotonic', lambda: now[0])
    rig = Rig()
    rig.guard('b')
    assert not rig.calls  # Powered but idle does not keep any motion alive.
    rig.motion_keepalive = True
    for tick in range(101):
        now[0] = 100. + tick*.02
        rig.guard('b')
    assert 9 <= len(rig.calls) <= 11
    assert all(name == 'send_single_point_heartbeat' and typ == 'SendSinglePointHeartbeat'
               for name, typ, kw in rig.calls)
    assert all(kw['timeout'] == .5 for name, typ, kw in rig.calls)


@pytest.mark.parametrize('failure', ['lease expired', 'cancelled', 'stale feedback', 'controller fault'])
def test_failed_guard_never_renews_vendor_motion(failure):
    rig = Rig(); rig.motion_keepalive = True; rig.fault = failure
    with pytest.raises(RuntimeError, match=failure): rig.guard('b')
    assert not rig.calls


def test_wrong_partition_mode_or_lost_watchdog_never_renews():
    rig = Rig(); rig.motion_keepalive = True
    rig.status.powered_mask = 1
    with pytest.raises(RuntimeError, match='模式'): rig.guard('b')
    rig.status.powered_mask = 4
    rig.watch = None
    with pytest.raises(RuntimeError, match='看门狗'): rig.guard('b')
    assert not rig.calls


def test_stop_disarms_before_stop_rpc_even_when_stop_rpc_fails():
    rig = Rig(); rig.motion_keepalive = True; rig.goal_handle = None
    def call(*args, **kwargs):
        assert not rig.motion_keepalive
        raise RuntimeError('transport failed')
    rig.call = call
    with pytest.raises(RuntimeError, match='transport failed'): rig.stop()
    rig.renew_motion_heartbeat()
    assert not rig.calls


@pytest.mark.parametrize('readonly,owner', [(True,'b'),(False,None)])
def test_readonly_or_no_owner_never_sends(readonly, owner):
    rig = Rig(); rig.motion_keepalive = True; rig.readonly = readonly; rig.owned = owner
    rig.renew_motion_heartbeat()
    assert not rig.calls


def test_vendor_watchdog_motion_requires_continuous_renewal(monkeypatch):
    # Emulate the measured failure: a 4 s move stops after 1.5 s without a
    # frame; the caller-driven guard keeps it alive past that deadline.
    now = [100.]
    monkeypatch.setattr('robot_smoke.manual_joint_control.time.monotonic', lambda: now[0])
    def run(renew):
        rig = Rig(); rig.motion_keepalive = renew
        last_frame = now[0]; moved = 0.; halted = False
        def send(name, typ, **kwargs):
            nonlocal last_frame
            last_frame = now[0]
        rig.call = send
        for i in range(200):
            rig.guard('b')
            if now[0]-last_frame >= 1.5: halted = True
            if not halted: moved += .02
            now[0] += .02
        return moved, halted
    without, halted = run(False)
    assert halted and without == pytest.approx(1.5, abs=.03)
    with_frames, halted = run(True)
    assert not halted and with_frames == pytest.approx(4.)


@pytest.mark.parametrize('lift', [False, True])
def test_missing_bridge_refuses_before_any_power_request(lift):
    rig = Rig(); rig.owned = None
    rig.status = SimpleNamespace(state=0, powered_mask=0, robot_mode=3)
    rig.angles = lambda key: [0.]*5
    rig.limits = lambda key: ([-100.]*5,[100.]*5)
    def missing(): raise RuntimeError('missing heartbeat bridge')
    rig.require_motion_heartbeat = missing
    rig.start_watchdog = lambda: pytest.fail('must refuse before taking power ownership')
    with pytest.raises(RuntimeError, match='missing heartbeat'):
        if lift: LiftRobot.prepare_body(rig, {'start_deg':[0.]*5})
        else: rig.power_on('b')
    assert not rig.calls and rig.owned is None
