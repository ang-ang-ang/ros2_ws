#!/usr/bin/env python3
"""Explicit opt-in: left joint 7 +0.5 degrees and back, then power off.

Requires a person at the physical emergency stop and a clear workspace.
Run on the robot with the ROS/inex overlays sourced, alongside inspect_robot.py.
"""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_service
from sensor_msgs.msg import JointState
from diagnostic_msgs.msg import DiagnosticArray
from inex_ros2_interface.msg import RobotSystemStatus
from inex_ros2_interface.action import MoveTo
from inspect_robot import Inspector, plain


def watchdog(directory):
    """Independent process: stop/power off on stale heartbeat or 40s deadline."""
    directory = Path(directory)
    node = rclpy.create_node('inex_smoke_watchdog')
    (directory / 'watchdog.ready').touch()
    start = time.monotonic()
    while (directory / 'armed').exists():
        try:
            age = time.time() - (directory / 'heartbeat').stat().st_mtime
        except FileNotFoundError:
            age = 999
        if age > 2.5 or time.monotonic() - start > 40:
            for attempt in range(3):
                for name, typ, kwargs in [('stop_motion', 'StopMotion', {}), ('power_change', 'PowerChange', {'power_on': False, 'group': 1})]:
                    cls = get_service('inex_ros2_interface/srv/' + typ)
                    client = node.create_client(cls, '/inex/' + name)
                    if client.wait_for_service(timeout_sec=2):
                        request = cls.Request()
                        for key, value in kwargs.items():
                            setattr(request, key, value)
                        future = client.call_async(request)
                        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
                        print('watchdog', attempt, name, str(future.result()) if future.done() else 'timeout', flush=True)
                    node.destroy_client(client)
            break
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()


class MicroMotion(Inspector):
    def __init__(self, out, restore_origin=None):
        super().__init__(out)
        self.restore_origin = restore_origin
        self.node.destroy_node()
        self.node = rclpy.create_node('inex_micro_motion_smoke')
        self.trace = []
        self.origin = None
        self.stage = 'setup'
        self.watch = None
        for topic, cls in [('/inex/system_status', RobotSystemStatus),
                           ('/inex/joint_states', JointState), ('/diagnostics', DiagnosticArray)]:
            def callback(msg, topic=topic):
                # /diagnostics has multiple publishers, including cameras.
                # Keep controller freshness separate from unrelated status arrays.
                if topic == '/diagnostics' and not any(s.name == 'inex_controller' for s in msg.status):
                    return
                self.latest[topic] = msg
                self.times[topic] = [time.monotonic()]
                if topic == '/inex/joint_states':
                    self.trace.append([time.monotonic(), self.stage] + list(msg.position))
            self.subs.append(self.node.create_subscription(cls, topic, callback, qos_profile_sensor_data))

    def heartbeat(self):
        (self.out / 'heartbeat').touch()

    def tick(self, guard=False):
        self.heartbeat()
        rclpy.spin_once(self.node, timeout_sec=0.01)
        if guard:
            self.check()

    def spin(self, seconds, guard=False):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.tick(guard)

    def await_future(self, future, timeout, guard=False):
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            self.tick(guard)
        if not future.done():
            raise TimeoutError('ROS response timed out')
        return future.result()

    def call(self, name, typ, **kwargs):
        cls = get_service('inex_ros2_interface/srv/' + typ)
        client = self.node.create_client(cls, '/inex/' + name)
        entry = {'request': kwargs}
        self.report['services'].setdefault(name, []).append(entry)
        try:
            self.heartbeat()
            if not client.wait_for_service(timeout_sec=1):
                raise TimeoutError(name + ' unavailable')
            request = cls.Request()
            for key, value in kwargs.items():
                setattr(request, key, value)
            response = self.await_future(client.call_async(request), 4)
            entry['response'] = plain(response)
            print(name, kwargs, entry['response'], flush=True)
            if response.code != 0:
                raise RuntimeError(name + ' failed, code=' + str(response.code))
            return response
        except Exception as exc:
            entry['error'] = str(exc)
            raise
        finally:
            self.node.destroy_client(client)

    def check(self):
        for topic in ('/inex/system_status', '/inex/joint_states', '/diagnostics'):
            if topic not in self.latest or time.monotonic() - self.times[topic][-1] > 0.4:
                raise RuntimeError('stale feedback: ' + topic)
        status = self.latest['/inex/system_status']
        if status.state == 3 or status.session_phase == 2:
            raise RuntimeError('controller error state')
        if status.robot_mode != 0 or status.powered_mask != 1 or status.profile != 1:
            raise RuntimeError('unexpected mode, power mask or motion profile: ' + str(plain(status)))
        diagnostics = self.latest['/diagnostics']
        if not any(s.name == 'inex_controller' and 'fault_part_mask=0' in s.message for s in diagnostics.status):
            self.report['fault_diagnostic'] = plain(diagnostics)
            raise RuntimeError('controller fault diagnostic: ' + str(plain(diagnostics)))
        q = dict(zip(self.latest['/inex/joint_states'].name, self.latest['/inex/joint_states'].position))
        if self.origin:
            for name, initial in self.origin.items():
                delta = abs(math.degrees(q[name] - initial))
                if not math.isfinite(delta) or delta > (1.0 if name == 'left_7' else 0.6):
                    raise RuntimeError('unexpected joint displacement: ' + name + ' ' + str(delta))

    def move(self, positions, label):
        self.stage = label
        self.check()
        client = ActionClient(self.node, MoveTo, '/inex/move_to')
        handle = None
        try:
            if not client.wait_for_server(timeout_sec=1):
                raise TimeoutError('motion action unavailable')
            goal = MoveTo.Goal(part=1, motion_type=0, speed_scale=0.01)
            for attr, prefix, count in [('joint_body', 'body', 6), ('joint_head', 'head', 6),
                                        ('joint_left_arm', 'left', 7), ('joint_right_arm', 'right', 7)]:
                setattr(goal, attr, [math.degrees(positions[f'{prefix}_{i}']) for i in range(1, count+1)])
            self.report.setdefault('motions', []).append({'stage': label, 'goal': plain(goal)})
            handle = self.await_future(client.send_goal_async(goal), 2, True)
            if not handle.accepted:
                raise RuntimeError('motion goal rejected')
            response = self.await_future(handle.get_result_async(), 8, True)
            self.report['motions'][-1]['result'] = plain(response.result)
            self.report['motions'][-1]['action_status'] = response.status
            if response.status != 4 or not response.result.success or response.result.code != 0:
                raise RuntimeError('motion action failed: ' + str(response.result))
            self.spin(0.4, True)
            msg = self.latest['/inex/joint_states']
            measured = dict(zip(msg.name, msg.position))
            error = abs(math.degrees(measured['left_7'] - positions['left_7']))
            self.report['motions'][-1]['target_error_deg'] = error
            self.report['motions'][-1]['measured_joint7_deg'] = math.degrees(measured['left_7'])
            if error > 0.08:
                raise RuntimeError('position did not reach target, error=' + str(error))
            print(label, 'target error deg:', error, flush=True)
        except BaseException:
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
            raise
        finally:
            client.destroy()

    def run(self):
        self.spin(1.5)
        status = self.latest.get('/inex/system_status')
        if status is None or status.powered_mask != 0 or status.state != 0 or status.profile != 1:
            raise RuntimeError('requires idle, all power off, joint position profile')
        initial_mode = status.robot_mode
        self.report['initial_status'] = plain(status)
        limits = self.call('get_soft_limits', 'GetSoftLimits', part=1)
        joints = self.latest['/inex/joint_states']
        self.origin = dict(zip(joints.name, joints.position))
        if self.restore_origin:
            saved = json.loads(Path(self.restore_origin).read_text())['origin_deg']
            for i in range(1, 8):
                key = f'left_{i}'
                desired = math.radians(saved[key])
                if abs(desired - self.origin[key]) > math.radians(0.6):
                    raise RuntimeError('saved origin too far from present position')
                self.origin[key] = desired
            self.report['restore_origin_file'] = self.restore_origin
        target = dict(self.origin)
        target['left_7'] += math.radians(0.5)
        for i in range(7):
            value = math.degrees(target[f'left_{i+1}'])
            if not limits.q_min_deg[i] + 1 < value < limits.q_max_deg[i] - 1:
                raise RuntimeError('target outside soft-limit margin')
        self.report['origin_deg'] = {key: math.degrees(value) for key, value in self.origin.items()}
        self.heartbeat()
        (self.out / 'armed').touch()
        (self.out / 'watchdog.ready').unlink(missing_ok=True)
        watch_log = open(self.out / 'watchdog.log', 'w')
        self.watch = subprocess.Popen([sys.executable, __file__, '--out', str(self.out), '--watchdog'],
                                      stdout=watch_log, stderr=subprocess.STDOUT, start_new_session=True)
        end = time.monotonic() + 3
        while not (self.out / 'watchdog.ready').exists():
            self.tick()
            if time.monotonic() > end:
                raise TimeoutError('independent watchdog not ready')
        try:
            self.call('set_robot_mode', 'SetRobotMode', robot_mode=0)
            self.call('set_motion_profile', 'SetMotionProfile', part=1, profile=1)
            self.stage = 'power_on'
            self.call('power_change', 'PowerChange', power_on=True, group=1)
            end = time.monotonic() + 4
            while self.latest['/inex/system_status'].powered_mask != 1:
                self.tick()
                if time.monotonic() > end:
                    raise TimeoutError('left arm failed to power on')
            self.spin(0.5, True)
            self.report['powered_status'] = plain(self.latest['/inex/system_status'])
            self.move(target, 'outward_0.5deg')
            self.move(self.origin, 'return_to_origin')
            self.report['motion_pass'] = True
        finally:
            self.stage = 'cleanup'
            failures = []
            for name, typ, kwargs in [('stop_motion', 'StopMotion', {}),
                                      ('power_change', 'PowerChange', {'power_on': False, 'group': 1})]:
                try:
                    self.call(name, typ, **kwargs)
                except Exception as exc:
                    failures.append(str(exc))
            self.spin(0.8)
            off = self.latest['/inex/system_status'].powered_mask == 0
            self.report['confirmed_power_off'] = off
            if off:
                self.call('set_robot_mode', 'SetRobotMode', robot_mode=initial_mode)
                (self.out / 'armed').unlink(missing_ok=True)
                self.watch.wait(timeout=3)
            else:
                failures.append('power off unconfirmed; watchdog remains armed')
            self.spin(0.3)
            self.report['final_status'] = plain(self.latest['/inex/system_status'])
            self.report['cleanup_errors'] = failures
            if failures:
                raise RuntimeError('; '.join(failures))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', required=True)
    parser.add_argument('--watchdog', action='store_true')
    parser.add_argument('--execute-authorized-micro-motion', action='store_true')
    parser.add_argument('--restore-origin', help='prior motion.json; restore its left-arm initial pose')
    args = parser.parse_args()
    rclpy.init(args=['--ros-args', '--log-level', 'error'])
    if args.watchdog:
        watchdog(args.out)
    elif args.execute_authorized_micro_motion:
        task = MicroMotion(args.out, args.restore_origin)
        signal.signal(signal.SIGTERM, lambda *a: sys.exit('terminated'))
        try:
            task.run()
        except BaseException as exc:
            task.report['error'] = str(exc)
            raise
        finally:
            (task.out / 'motion.json').write_text(json.dumps(task.report, indent=2))
            with open(task.out / 'joint_trace.csv', 'w') as stream:
                writer = csv.writer(stream)
                writer.writerow(['monotonic_sec', 'stage'] + list(task.latest.get('/inex/joint_states', JointState()).name))
                writer.writerows(task.trace)
            task.node.destroy_node()
    else:
        parser.error('explicit --execute-authorized-micro-motion required')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
