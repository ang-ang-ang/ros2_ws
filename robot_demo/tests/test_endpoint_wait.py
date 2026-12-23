"""Regress the real failure: action says completed while feedback is still moving."""
import math
import sys
import time
from types import ModuleType, SimpleNamespace

import pytest

from robot_smoke.joint_control_core import EndpointTimeout, wait_for_endpoint
from robot_smoke.raise_waist import LiftRobot


class Clock:
    def __init__(self): self.now = 0.
    def __call__(self): return self.now
    def sleep(self, seconds): self.now += seconds


def test_early_action_result_waits_for_actual_motion_and_stability():
    clock=Clock(); progress=[]
    result=wait_for_endpoint(lambda:[5*min(clock.now,1.)],[5.],lambda:None,3,
        height=lambda q:q[0]/100,target_height=.05,on_sample=progress.append,
        clock=clock,sleep=clock.sleep)
    assert clock.now>=1.39
    assert result['endpoint_verified']
    assert any(p['phase']=='waiting_feedback' for p in progress)
    assert any(p['phase']=='settling' for p in progress)


def test_height_error_is_not_waived_even_when_joints_look_reached():
    clock=Clock()
    with pytest.raises(EndpointTimeout) as caught:
        wait_for_endpoint(lambda:[5.],[5.],lambda:None,.2,
            height=lambda q:.0018,target_height=.05,clock=clock,sleep=clock.sleep)
    assert '0.180 cm' in str(caught.value)
    assert '5.000 cm' in str(caught.value)
    assert caught.value.metrics['height_error_m']==pytest.approx(.0482)
    assert not caught.value.metrics['endpoint_verified']


def test_unreached_joints_fail_even_if_height_is_in_tolerance():
    clock=Clock()
    with pytest.raises(EndpointTimeout):
        wait_for_endpoint(lambda:[1.],[5.],lambda:None,.2,height=lambda q:.05,
            target_height=.05,clock=clock,sleep=clock.sleep)


def test_in_tolerance_but_unstable_feedback_does_not_complete():
    clock=Clock()
    with pytest.raises(EndpointTimeout):
        wait_for_endpoint(lambda:[5+.02*math.cos(clock.now*100)],[5.],lambda:None,1,
            clock=clock,sleep=clock.sleep)


def test_stop_during_feedback_wait_interrupts_before_target():
    clock=Clock()
    def guard():
        if clock.now>=.1: raise RuntimeError('cancelled')
    with pytest.raises(RuntimeError,match='cancelled'):
        wait_for_endpoint(lambda:[0.],[5.],guard,10,clock=clock,sleep=clock.sleep)
    assert clock.now<.2


def test_stale_feedback_is_not_mistaken_for_a_stable_window():
    def guard(): raise RuntimeError('stale feedback')
    def sample(): pytest.fail('must guard before reading')
    with pytest.raises(RuntimeError,match='stale'):
        wait_for_endpoint(sample,[5.],guard,10)


def test_joint_only_wait_and_total_deadline():
    clock=Clock()
    result=wait_for_endpoint(lambda:[5.],[5.],lambda:None,1,clock=clock,sleep=clock.sleep)
    assert result['endpoint_verified'] and result['height_error_m'] is None
    clock=Clock()
    with pytest.raises(EndpointTimeout):
        wait_for_endpoint(lambda:[5. if clock.now>1 else 0.],[5.],lambda:None,.5,
                          clock=clock,sleep=clock.sleep)
    assert clock.now==pytest.approx(.5)


def test_real_lift_loop_waits_after_early_action_before_next_segment_and_poweroff(monkeypatch):
    # Exercise LiftRobot.lift itself, with a driver that reports success instantly
    # but encoder movement taking 1.65 s, longer than the native 1.5 s
    # heartbeat deadline. Both feedback convergence and renewal are required.
    class Model:
        def fk(self,q):
            return [[1,0,0,0],[0,1,0,0],[0,0,1,q[0]/100],[0,0,0,1]]

    class Rig(LiftRobot):
        def __init__(self):
            self.owned=None;self.trace=[];self.goal_handle=None
            self.readonly=False
            self.q=[0.]*5;self.start_q=list(self.q);self.target=list(self.q)
            self.started=None;self.sent=[];self.off_at=None;self.last_send=None
            self.motion_keepalive=False;self.last_motion_heartbeat=0.
            self.last_frame=None;self.frames=0;self.halted_at=None
        def angles(self,key):
            if key!='b':return [0.]*(3 if key=='h' else 7)
            now=time.monotonic()
            if self.started and now-self.last_frame>=1.5 and self.halted_at is None:
                self.halted_at=now
            fraction=min(1.,((self.halted_at or now)-self.started)/1.65) if self.started else 0.
            return [a+(b-a)*fraction for a,b in zip(self.start_q,self.target)]
        def get(self,topic):
            if topic=='/inex/com_state':return SimpleNamespace(valid=True,position=SimpleNamespace(x=0.,y=0.))
            return SimpleNamespace(state=0,powered_mask=4 if self.owned else 0,robot_mode=4 if self.owned else 3)
        def guard(self,*args):self.renew_motion_heartbeat()
        def call(self,name,typ,**kwargs):
            assert (name,typ)==('send_single_point_heartbeat','SendSinglePointHeartbeat')
            self.last_frame=time.monotonic();self.frames+=1
            return SimpleNamespace(code=0)
        def prepare_body(self,plan):self.owned='b'
        def power_off(self):
            self.q=self.angles('b');self.start_q=self.target=list(self.q);self.started=None
            self.owned=None;self.off_at=time.monotonic()
        def wait_future(self,future,*args):return future.result()

    rig=Rig()
    result=SimpleNamespace(status=4,result=SimpleNamespace(success=True,code=0,message='completed'))
    class Future:
        def __init__(self,value):self.value=value
        def result(self):return self.value
    class Handle:
        accepted=True
        def get_result_async(self):return Future(result)
    class ActionClient:
        def __init__(self,*args):pass
        def wait_for_server(self,**kwargs):return True
        def send_goal_async(self,goal):
            rig.start_q=rig.angles('b');rig.target=goal.joint_body[:5]
            rig.started=time.monotonic();rig.last_send=rig.started
            rig.last_frame=rig.started;rig.halted_at=None
            rig.sent.append((rig.started,list(rig.start_q)))
            return Future(Handle())
        def destroy(self):pass
    for name in ('rclpy','inex_ros2_interface'):
        module=ModuleType(name);module.__path__=[];monkeypatch.setitem(sys.modules,name,module)
    action=ModuleType('rclpy.action');action.ActionClient=ActionClient
    monkeypatch.setitem(sys.modules,'rclpy.action',action)
    action=ModuleType('inex_ros2_interface.action');action.MoveTo=SimpleNamespace(Goal=SimpleNamespace)
    monkeypatch.setitem(sys.modules,'inex_ros2_interface.action',action)
    rig.node=object()
    segments=[{'target_deg':[5.,0.,0.,0.,0.],'end_height_m':.05},
              {'target_deg':[10.,0.,0.,0.,0.],'end_height_m':.10}]
    plan={'start_deg':[0.]*5,'target_deg':[10.,0.,0.,0.,0.],
          'height_m':.10,'start_outside_soft_limits':[]}
    report={'trajectory_checks':{'segments':segments}}
    rig.lift(plan,Model(),[-100.]*5,[100.]*5,.01,report,segment_timeout=4)
    assert report['motion_pass']
    assert all(entry['endpoint_verified'] for entry in report['motions'])
    assert rig.sent[1][1][0]==pytest.approx(5.)
    assert rig.sent[1][0]-rig.sent[0][0]>=2.0
    assert rig.off_at-rig.last_send>=2.0
    assert rig.frames>=16 and rig.halted_at is None
    assert not rig.motion_keepalive
    assert rig.q[0]==pytest.approx(10.)
    assert rig.owned is None
