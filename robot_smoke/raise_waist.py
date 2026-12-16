#!/usr/bin/env python3
"""Plan or execute a URDF-verified body lift. Default: read-only planning.

Parked recovery requires a reference pose explicitly confirmed by the operator.
Controller limits remain unchanged. Controller rejection terminates the attempt.
"""
import argparse
import csv
import fcntl
import json
import math
from pathlib import Path
import signal
import sys
import time

try:
    from .manual_joint_control import Robot
    from .joint_control_core import PARTS, finite_number, wait_for_endpoint
    from .waist_kinematics import WaistModel
except ImportError:  # Direct CLI execution on the robot.
    from manual_joint_control import Robot
    from joint_control_core import PARTS, finite_number, wait_for_endpoint
    from waist_kinematics import WaistModel


def pose_from_transform(transform):
    from scipy.spatial.transform import Rotation
    import numpy as np
    quaternion = Rotation.from_matrix(np.array(transform)[:3,:3]).as_quat()
    return [transform[i][3] for i in range(3)] + [quaternion[3],*quaternion[:3]]


def rotation_error(a,b):
    trace=sum(a[k][i]*b[k][i] for k in range(3) for i in range(3))
    return math.acos(max(-1.,min(1.,(trace-1.)/2.)))


class LiftRobot(Robot):
    def __init__(self, readonly):
        super().__init__(readonly=readonly)
        from inex_ros2_interface.msg import ComState
        from rclpy.qos import qos_profile_sensor_data
        def callback(msg):
            with self.lock:
                self.latest['/inex/com_state']=(time.monotonic(),msg)
        self.subs.append(self.node.create_subscription(ComState,'/inex/com_state',callback,qos_profile_sensor_data))
        self.trace=[]

    def prepare_body(self, plan):
        status=self.healthy()
        if status.state != 0 or status.powered_mask != 0:
            raise RuntimeError('Requires idle robot with all power off')
        if max(abs(a-b) for a,b in zip(self.angles('b'),plan['start_deg']))>.1:
            raise RuntimeError('Body pose changed after planning')
        self.require_motion_heartbeat()
        self.start_watchdog()
        self.original_mode=status.robot_mode
        self.owned='b'
        self.write_session(PARTS['b'])
        self.call('set_robot_mode','SetRobotMode',robot_mode=4)
        self.call('set_motion_profile','SetMotionProfile',part=0,profile=1)
        # Some installed runtime versions return -3 while body power-up is
        # still in progress. Do not retry or reset; require real feedback.
        reply=self.call('power_change','PowerChange',timeout=8,accepted_codes=(0,-3),power_on=True,group=3)
        print('body power request code:',reply.code,flush=True)
        deadline=time.monotonic()+5
        while self.get('/inex/system_status').powered_mask != 4:
            if time.monotonic()>deadline:
                raise RuntimeError('Body power-on was not confirmed')
            time.sleep(.02)
        self.guard('b')

    def recover_with_jog(self, plan, lower, upper, guard, report):
        """Runtime-requested joint JOG recovery, no outside-limit position target.

        Visit small URDF lift increments; jog one axis at <=1% at a time.
        Every jog is stopped before another axis starts. Never jog farther
        outside a limit, or backwards along the verified recovery direction.
        """
        start,target=plan['start_deg'],plan['target_deg']
        signs=[1 if b>a else -1 for a,b in zip(start,target)]
        report['jog_recovery']={'commands':0,'controller_requested_axis_jog':True}
        def inside(q):
            return all(lo+.08<=value<=hi-.08 for value,lo,hi in zip(q,lower,upper))
        deadline=time.monotonic()+180
        for point in plan['points']:
            if inside(self.angles('b')):
                break
            for axis in (0,1,2):
                guard()
                before=self.angles('b')
                remaining=point['degrees'][axis]-before[axis]
                if remaining*signs[axis]<=.012:
                    continue
                if abs(remaining)>.3:
                    raise RuntimeError('Recovery waypoint step >0.3 degree')
                lo,hi=lower[axis],upper[axis]
                direction=signs[axis]
                if before[axis]>hi and direction!= -1 or before[axis]<lo and direction!=1:
                    raise RuntimeError('JOG would move outward from a soft limit')
                try:
                    self.call('start_jog','StartJog',timeout=.7,space=0,part=0,axis=axis,direction=direction,speed_scale=.01)
                    self.motion_keepalive=True
                    self.last_motion_heartbeat=0.
                    report['jog_recovery']['commands']+=1
                    segment_end=time.monotonic()+max(2,abs(remaining)/.1+1)
                    while True:
                        guard()
                        actual=self.angles('b')[axis]
                        if (actual-before[axis])*direction<-.03:
                            raise RuntimeError('JOG feedback moves in the wrong direction')
                        if direction*(point['degrees'][axis]-actual)<=.006:
                            break
                        if time.monotonic()>segment_end or time.monotonic()>deadline:
                            raise TimeoutError('Axis JOG recovery timed out')
                        time.sleep(.01)
                finally:
                    self.motion_keepalive=False
                    self.call('stop_jog','StopJog',timeout=.7)
                # RobotSystemStatus can return READY before the planner's
                # jerk-limited braking has ended. Wait for measured settling,
                # rather than issuing another start as soon as READY appears.
                settle_deadline=time.monotonic()+2
                settle_start=time.monotonic()
                stable_since=settle_start
                previous=self.angles('b')[axis]
                while True:
                    guard()
                    status=self.get('/inex/system_status')
                    now=time.monotonic()
                    measured=self.angles('b')[axis]
                    if abs(measured-previous)>.003:
                        stable_since=now
                    previous=measured
                    if status.state==1 and status.session_phase==0 and now-settle_start>.3 and now-stable_since>.2:
                        break
                    if time.monotonic()>settle_deadline:
                        raise TimeoutError('JOG did not return to ready state')
                    time.sleep(.02)
            if round(point['height_m']*1000)%10==0:
                print(f"JOG recovery progress: planned lift {point['height_m']*100:.1f} cm, body={self.angles('b')}",flush=True)
        actual=self.angles('b')
        if not inside(actual):
            raise RuntimeError('JOG recovery did not reach the valid range')
        report['jog_recovery']['recovered_body_deg']=actual
        print('Axis JOG recovery reached soft-limit interior:',actual,flush=True)

    def lift(self, plan, model, lower, upper, speed, report, axis_jog_recovery=False, segment_timeout=90):
        from rclpy.action import ActionClient
        from inex_ros2_interface.action import MoveTo
        start,target=plan['start_deg'],plan['target_deg']
        t0=model.fk(start)
        com0=self.get('/inex/com_state')
        if not com0.valid:
            raise RuntimeError('COM feedback is invalid')
        def guard():
            self.guard('b',start,target)
            q=self.angles('b')
            for i,(value,initial,lo,hi) in enumerate(zip(q,start,lower,upper)):
                if max(lo-value,value-hi,0)>max(lo-initial,initial-hi,0)+.25:
                    raise RuntimeError(f'J{i+1} moved farther outside limits')
            t=model.fk(q)
            height=t[2][3]-t0[2][3]
            lateral=math.hypot(t[0][3]-t0[0][3],t[1][3]-t0[1][3])
            angle=rotation_error(t0,t)
            if height<-.003 or height>plan['height_m']+.005 or lateral>.008 or angle>math.radians(1.):
                raise RuntimeError('Torso pose deviated from the planned lift')
            com=self.get('/inex/com_state')
            if not com.valid or math.hypot(com.position.x-com0.position.x,com.position.y-com0.position.y)>.03:
                raise RuntimeError('COM invalid or shifted horizontally >3 cm')
            self.trace.append([time.monotonic(),height,lateral,math.degrees(angle),*q])
        client=ActionClient(self.node,MoveTo,'/inex/move_to')
        try:
            if not client.wait_for_server(timeout_sec=2):
                raise RuntimeError('MoveTo action unavailable')
            self.prepare_body(plan)
            time.sleep(.3)
            guard()
            if plan['start_outside_soft_limits'] and axis_jog_recovery:
                self.recover_with_jog(plan,lower,upper,guard,report)
                guard()
            segments=report['trajectory_checks']['segments']
            report['motions']=[]
            for index,segment in enumerate(segments,1):
                guard()
                segment_deadline = time.monotonic()+segment_timeout
                goal=MoveTo.Goal(part=0,motion_type=0,speed_scale=speed)
                for key,part in PARTS.items():
                    angles=segment['target_deg'] if key=='b' else self.angles(key)
                    setattr(goal,part.goal_field,list(angles)+[0.]*(part.capacity-len(angles)))
                print(f"Lift segment {index}/{len(segments)}: cumulative target +{segment['end_height_m']*100:.2f} cm; Ctrl+C stops it.",flush=True)
                self.goal_handle=self.wait_future(client.send_goal_async(goal),3)
                if not self.goal_handle.accepted:
                    raise RuntimeError('Controller rejected lift goal')
                self.motion_keepalive=True
                self.last_motion_heartbeat=0.
                result=self.wait_future(self.goal_handle.get_result_async(),max(0.,segment_deadline-time.monotonic()),guard)
                report['action_status']=result.status
                report['action_result']={'success':result.result.success,'code':result.result.code,'message':result.result.message}
                entry={'segment':index,'end_height_m':segment['end_height_m'],
                       'action_status':result.status,'action_result':dict(report['action_result']),
                       'endpoint_verified':False,'phase':'waiting_feedback'}
                report['motions'].append(entry)
                if result.status!=4 or not result.result.success or result.result.code!=0:
                    raise RuntimeError('Controller did not execute lift: '+str(report['action_result']))
                print(f'Action result received; waiting for measured endpoint of segment {index}.',flush=True)
                wait_for_endpoint(lambda:self.angles('b'),segment['target_deg'],guard,
                                  max(0.,segment_deadline-time.monotonic()),
                                  height=lambda q:model.fk(q)[2][3]-t0[2][3],
                                  target_height=segment['end_height_m'],on_sample=entry.update)
                print(f"Segment {index} complete: measured total lift {entry['measured_lift_m']*100:.3f} cm",flush=True)
                self.motion_keepalive=False
            actual=self.angles('b')
            transform=model.fk(actual)
            error=max(abs(a-b) for a,b in zip(actual,target))
            dz=transform[2][3]-t0[2][3]
            report['measured_target_deg']=actual
            report['measured_lift_m']=dz
            report['maximum_joint_error_deg']=error
            if error>.3 or abs(dz-plan['height_m'])>.002 or any(not lo<=q<=hi for q,lo,hi in zip(actual,lower,upper)):
                raise RuntimeError('Lift did not meet endpoint tolerances')
            report['motion_pass']=True
            print(f'Lift reached: {dz*100:.3f} cm; max joint error {error:.3f} deg',flush=True)
        finally:
            self.motion_keepalive=False
            if self.owned is not None:
                self.power_off()
            self.goal_handle=None
            client.destroy()
            time.sleep(.5)
            report['final_status']={key:getattr(self.get('/inex/system_status'),key) for key in ('state','powered_mask','robot_mode')}
            report['final_body_deg']=self.angles('b')
            report['lift_after_power_off_m']=model.fk(report['final_body_deg'])[2][3]-t0[2][3]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--height-cm',type=finite_number,default=10.,help='relative lift this run, >0 and <=10 cm; default 10')
    parser.add_argument('--speed',type=finite_number,default=.01)
    parser.add_argument('--execute',action='store_true')
    parser.add_argument('--parked-recovery',action='store_true')
    parser.add_argument('--axis-jog-recovery',action='store_true',help='Use native axis JOG to recover a confirmed parked pose before PTP')
    parser.add_argument('--park-reference')
    parser.add_argument('--out',default='/home/user/robot_smoke/waist_lift_result.json')
    args=parser.parse_args()
    if not 0<args.height_cm<=10 or not 0<args.speed<=.02:
        parser.error('Height must be >0 and <=10 cm per run; speed must be >0 and <=0.02')
    if args.axis_jog_recovery and not args.parked_recovery:
        parser.error('--axis-jog-recovery requires --parked-recovery')
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=['--ros-args','--log-level','error'],signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT,signal.default_int_handler)
    signal.signal(signal.SIGTERM,lambda *_:sys.exit(1))
    signal.signal(signal.SIGHUP,lambda *_:sys.exit(1))
    robot=None
    lock=None
    report={'executed':False,'motion_pass':False}
    code=0
    try:
        if args.execute:
            lock=open('/tmp/inex_manual_control.lock','a')
            try:
                fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError:
                raise RuntimeError('已有手动或抬升控制会话运行；请先在原会话输入 q，再运行此命令。')
        robot=LiftRobot(readonly=not args.execute)
        model=WaistModel('/opt/inex/config/robot/huaqin_20260924/urdf/huaqin_20260924.urdf')
        q=robot.angles('b')
        lower,upper=robot.limits('b')
        plan=model.plan_lift(q,args.height_cm/100,lower,upper)
        report['plan']=plan
        runtime_fk=robot.call('calc_fk','CalcFk',part=0,use_measured=False,frame_mode=0,joints=[math.radians(x) for x in q])
        own_pose=pose_from_transform(model.fk(q))
        pos_error=math.dist(own_pose[:3],runtime_fk.pose[:3])
        ori_dot=abs(sum(a*b for a,b in zip(own_pose[3:],runtime_fk.pose[3:])))
        report['fk_cross_check']={'position_error_m':pos_error,'quaternion_abs_dot':ori_dot,'runtime_pose':list(runtime_fk.pose)}
        if pos_error>1e-6 or abs(ori_dot-1)>1e-8:
            raise RuntimeError('URDF FK disagrees with controller FK; no motion allowed')
        reference=json.loads(Path(args.park_reference).read_text()) if args.park_reference else None
        if plan['start_outside_soft_limits'] and not args.parked_recovery:
            raise RuntimeError('Start is outside limits. Only an operator-confirmed parked recovery can be considered.')
        report['trajectory_checks']=model.split_lift_plan(plan,lower,upper,reference)
        print('Start deg:',q,flush=True)
        print('Target deg:',plan['target_deg'],flush=True)
        print('FK cross-check:',report['fk_cross_check'],flush=True)
        print('Trajectory checks:',{key:value for key,value in report['trajectory_checks'].items() if key!='segments'},flush=True)
        if args.execute:
            report['executed']=True
            robot.lift(plan,model,lower,upper,args.speed,report,args.axis_jog_recovery)
        else:
            print('Planning only; no power-on or motion request sent.',flush=True)
    except BaseException as exc:
        report['error']=str(exc)
        print('Lift stopped:',str(exc),file=sys.stderr,flush=True)
        code=1
    finally:
        if robot:
            robot.close()
            with open(str(args.out)+'.trace.csv','w') as output:
                writer=csv.writer(output)
                writer.writerow(['monotonic_sec','height_m','lateral_m','tilt_deg','j1_deg','j2_deg','j3_deg','j4_deg','j5_deg'])
                writer.writerows(robot.trace)
        if lock:
            lock.close()
        Path(args.out).write_text(json.dumps(report,indent=2))
        rclpy.shutdown()
    return code


if __name__=='__main__':
    sys.exit(main())
