#!/usr/bin/env python3
"""Read live iNex status/cameras; optionally test stop and invalid-goal rejection.

Run on robot with its ROS 2 and inex_ros overlays sourced. Never powers on.
"""
import argparse
import json
import math
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message, get_service
from sensor_msgs.msg import Image
from inex_ros2_interface.action import MoveTo


def plain(msg):
    return json.loads(json.dumps(message_to_ordereddict(msg)))


class Inspector:
    def __init__(self, out):
        self.out = Path(out)
        self.out.mkdir(parents=True, exist_ok=True)
        self.node = rclpy.create_node('inex_smoke_inspector')
        self.report = {'local_time': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
                       'topics': {}, 'services': {}, 'images': {}}
        self.subs = []
        self.latest = {}
        self.times = {}

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def call(self, name, typ, **kwargs):
        cls = get_service('inex_ros2_interface/srv/' + typ)
        client = self.node.create_client(cls, '/inex/' + name)
        request = cls.Request()
        for key, value in kwargs.items():
            setattr(request, key, value)
        entry = {'request': kwargs}
        self.report['services'].setdefault(name, []).append(entry)
        try:
            if not client.wait_for_service(timeout_sec=3):
                raise TimeoutError('service discovery timeout')
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=5)
            if not future.done():
                raise TimeoutError('service response timeout')
            response = future.result()
            entry['response'] = plain(response)
            print(name, kwargs, entry['response'], flush=True)
            return response
        except Exception as exc:
            entry['error'] = str(exc)
            print(name, 'ERROR', str(exc), flush=True)
        finally:
            self.node.destroy_client(client)

    def collect(self, seconds):
        self.spin(2)
        topics = dict(self.node.get_topic_names_and_types())
        self.report['graph'] = topics
        for topic, types in topics.items():
            if topic.startswith('/inex/') and topic != '/inex/servo_cmd' or topic in (
                '/diagnostics', '/motion_ctl/gripper/left/state',
                '/motion_ctl/gripper/right/state', '/controller/odom') or types == ['sensor_msgs/msg/Image']:
                cls = get_message(types[0])
                def callback(msg, topic=topic):
                    self.latest[topic] = msg
                    self.times.setdefault(topic, []).append(time.monotonic())
                    if topic == '/diagnostics':
                        for status in msg.status:
                            self.report.setdefault('diagnostics_by_name', {})[status.name] = plain(status)
                self.subs.append(self.node.create_subscription(cls, topic, callback, qos_profile_sensor_data))
        self.spin(seconds)
        for topic, msg in self.latest.items():
            timestamps = self.times[topic]
            hz = (len(timestamps) - 1) / (timestamps[-1] - timestamps[0]) if len(timestamps) > 1 else 0
            entry = {'samples': len(timestamps), 'observed_hz': hz,
                     'last_receive_age_sec': time.monotonic() - timestamps[-1]}
            self.report['topics'][topic] = entry
            if isinstance(msg, Image):
                entry.update(width=msg.width, height=msg.height, encoding=msg.encoding,
                             frame_id=msg.header.frame_id, stamp=plain(msg.header.stamp))
                self.save_image(topic, msg)
            else:
                entry['latest'] = plain(msg)

    def save_image(self, topic, msg):
        stem = topic.strip('/').replace('/', '_')
        dtype = np.uint16 if msg.encoding in ('16UC1', 'mono16') else np.float32 if msg.encoding == '32FC1' else np.uint8
        channels = 3 if msg.encoding in ('rgb8', 'bgr8') else 4 if msg.encoding in ('rgba8', 'bgra8') else 1
        pixels = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, msg.step // np.dtype(dtype).itemsize)
        pixels = pixels[:, :msg.width * channels].reshape((msg.height, msg.width, channels) if channels > 1 else (msg.height, msg.width))
        if msg.encoding == 'rgb8':
            pixels = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
        elif msg.encoding == 'rgba8':
            pixels = cv2.cvtColor(pixels, cv2.COLOR_RGBA2BGRA)
        info = {'topic': topic, 'encoding': msg.encoding, 'min': float(np.nanmin(pixels)),
                'max': float(np.nanmax(pixels)), 'mean': float(np.nanmean(pixels)),
                'std': float(np.nanstd(pixels))}
        if dtype in (np.uint16, np.float32):
            raw = self.out / (stem + '.npy')
            np.save(raw, pixels)
            valid = np.isfinite(pixels) & (pixels > 0)
            info['valid_fraction'] = float(valid.mean())
            if valid.any():
                info['positive_median_raw'] = float(np.median(pixels[valid]))
            preview = cv2.applyColorMap(np.uint8(np.clip(pixels.astype(float) / (3000 if dtype == np.uint16 else 3) * 255, 0, 255)), cv2.COLORMAP_TURBO)
            preview[~valid] = 0
            cv2.imwrite(str(self.out / (stem + '_preview.jpg')), preview)
            if dtype == np.uint16:
                cv2.imwrite(str(self.out / (stem + '.png')), pixels)
        else:
            cv2.imwrite(str(self.out / (stem + '.jpg')), pixels)
        self.report['images'][topic] = info

    def queries(self):
        for name, typ in [('power_state', 'PowerState'), ('robot_mode', 'RobotMode'), ('operation_state', 'OperationState')]:
            self.call(name, typ)
        for part in range(4):
            for name, typ in [('get_soft_limits', 'GetSoftLimits'), ('get_motion_limits', 'GetMotionLimits'), ('get_collision_config', 'GetCollisionConfig')]:
                self.call(name, typ, part=part)
        for part in (1, 2):
            fk = self.call('calc_fk', 'CalcFk', part=part, use_measured=True, frame_mode=0, joints=[])
            if fk is not None and fk.code == 0:
                ik = self.call('calc_ik', 'CalcIk', part=part, use_measured_seed=True, frame_mode=0, pose=list(fk.pose), seed=[])
                if ik is not None and ik.code == 0:
                    roundtrip = self.call('calc_fk', 'CalcFk', part=part, use_measured=False, frame_mode=0, joints=list(ik.joints))
                    if roundtrip is not None and roundtrip.code == 0:
                        self.report.setdefault('fk_ik_roundtrip', {})[str(part)] = {
                            'position_error_m': math.dist(fk.pose[:3], roundtrip.pose[:3]),
                            'quaternion_abs_dot': abs(sum(a*b for a,b in zip(fk.pose[3:],roundtrip.pose[3:]))) }

    def stationary_control(self):
        # Check a fresh idle, unpowered state before calling stop services.
        self.spin(0.5)
        status = self.latest.get('/inex/system_status')
        if status is None or time.monotonic() - self.times['/inex/system_status'][-1] > 1 or status.powered_mask != 0 or status.state != 0:
            self.report['control_skipped'] = 'requires fresh, idle, unpowered state'
            return
        self.call('stop_motion', 'StopMotion')
        self.call('halt', 'Halt', part=255)
        client = ActionClient(self.node, MoveTo, '/inex/move_to')
        try:
            if not client.wait_for_server(timeout_sec=3):
                raise TimeoutError('action server unavailable')
            # Driver rejects speed_scale=0 before starting any execution.
            goal = MoveTo.Goal(part=1, motion_type=0, speed_scale=0.0)
            future = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=4)
            if not future.done():
                raise TimeoutError('goal response timeout')
            handle = future.result()
            self.report['invalid_goal_rejected'] = not handle.accepted
            if handle.accepted:
                handle.cancel_goal_async()
                self.call('stop_motion', 'StopMotion')
                raise RuntimeError('invalid goal unexpectedly accepted')
            print('invalid_goal_rejected', True, flush=True)
        finally:
            client.destroy()
        self.spin(1)
        self.report['status_after_control'] = plain(self.latest['/inex/system_status'])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', required=True)
    parser.add_argument('--seconds', type=float, default=6)
    parser.add_argument('--control-smoke', action='store_true')
    parser.add_argument('--images-only', action='store_true')
    args = parser.parse_args()
    rclpy.init(args=['--ros-args', '--log-level', 'error'])
    inspector = Inspector(args.out)
    try:
        inspector.collect(args.seconds)
        if not args.images_only:
            inspector.queries()
        if args.control_smoke:
            inspector.stationary_control()
    finally:
        path = inspector.out / 'inspection.json'
        path.write_text(json.dumps(inspector.report, indent=2, ensure_ascii=False))
        print('report:', path, flush=True)
        inspector.node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
