"""A model-bound arm ready pose, preflighted in full before sequential execution.

This is a joint posture command, separate from alarm reset and zero calibration.
It uses the same guarded MoveTo / heartbeat / measured settling as endpoint PTP.
"""
import copy
import json
import math
from pathlib import Path
import threading
import time
from uuid import uuid4

import numpy as np
from scipy.spatial.transform import Rotation

from robot_demo.calibration.core import homogeneous, angle
from robot_smoke.joint_control_core import PARTS
from .endpoint import positions, pose_data, MAX_ENDPOINT_DISTANCE_MM, MAX_PATH_EXCURSION_MM, SEGMENT_TIMEOUT_SECONDS

ROOT = Path(__file__).resolve().parent.parent
MAX_RESET_SEGMENTS = 128
PREVIEW_SECONDS = 45


def link_transform(model, q, child):
    """FK of a named URDF link; callers first validate the full arm with model.fk."""
    values = {model.mapping.get(k, k): v for k, v in q.items()}
    chain = []; seen = set()
    while child != model.base:
        if child in seen or child not in model.joints:
            raise ValueError('准备位 URDF 链不完整或包含环')
        seen.add(child); joint = model.joints[child]; chain.append(joint)
        child = joint.find('parent').get('link')
    T = np.eye(4)
    for joint in reversed(chain):
        origin = joint.find('origin')
        xyz = np.fromstring(origin.get('xyz', '0 0 0') if origin is not None else '0 0 0', sep=' ')
        rpy = np.fromstring(origin.get('rpy', '0 0 0') if origin is not None else '0 0 0', sep=' ')
        T = T @ homogeneous(Rotation.from_euler('xyz', rpy).as_matrix(), xyz)
        typ = joint.get('type')
        if typ == 'fixed': continue
        name = joint.get('name'); value = values[name] * model.joint_signs.get(name, 1)
        node = joint.find('axis'); axis = np.fromstring(node.get('xyz', '1 0 0'), sep=' ')
        axis /= np.linalg.norm(axis)
        if typ in ('revolute', 'continuous'):
            T = T @ homogeneous(Rotation.from_rotvec(axis * value).as_matrix(), [0, 0, 0])
        elif typ == 'prismatic': T = T @ homogeneous(np.eye(3), axis * value)
        else: raise ValueError('准备位不支持此 URDF 关节类型')
    return T


class ArmReset:
    def __init__(self, backend):
        self.backend = backend
        self.endpoint = backend.endpoint
        self.model = self.endpoint.model
        self.config = json.loads((ROOT / 'config/arm_ready_pose.json').read_text())
        if self.config['urdf_sha256'] != self.model.urdf_sha256:
            raise ValueError('手臂准备位与当前 URDF 校验值不一致，拒绝加载')
        self.plans = {}; self.lock = threading.RLock()
        self.joints = {j.get('name'): j for j in self.model.joints.values()}
        for part in ('l', 'r'):
            self._limits(part, self.config['targets_deg'][part])
        for geometry in self.definition()['target_geometry'].values():
            if not np.allclose(geometry['upper_arm_axis'], [0, 0, -1], atol=1e-6) or not np.allclose(geometry['forearm_axis'], [1, 0, 0], atol=1e-6):
                raise ValueError('准备位关节映射未通过躯干轴向检查，拒绝加载')

    def _limits(self, part, degrees, feedback=None):
        q = np.asarray(degrees, dtype=float)
        if q.shape != (7,) or not np.isfinite(q).all(): raise ValueError('手臂准备位必须为 7 个有效关节角')
        group = self.model.groups[PARTS[part].model_key]
        for i, name in enumerate(group['joints']):
            joint = self.joints[name]; limit = joint.find('limit')
            value = math.radians(q[i]) * self.model.joint_signs.get(name, 1)
            if joint.get('type') != 'continuous' and not float(limit.get('lower')) <= value <= float(limit.get('upper')):
                raise ValueError(f'{PARTS[part].label} J{i+1} 超出 URDF 限位')
        if feedback is not None:
            expected = [f'{PARTS[part].prefix}_{i+1}' for i in range(7)]
            if feedback['names'] != expected or any(len(feedback[key]) != 7 or not np.isfinite(feedback[key]).all() for key in ('degrees', 'lower_deg', 'upper_deg')):
                raise ValueError('手臂关节反馈名称、顺序或限位数值异常')
            if feedback['out_of_limits']: raise ValueError('手臂反馈超限，禁止准备位动作')
            if np.any(q < feedback['lower_deg']) or np.any(q > feedback['upper_deg']):
                raise ValueError('手臂准备位超出硬件软限位')

    def geometry(self, q, part, frame='base_link'):
        group = self.model.groups[PARTS[part].model_key]
        self.model.fk(q, PARTS[part].model_key)
        # Joint 2 is the shoulder pitch centre, joint 4 the elbow, joint 5 the wrist.
        links = [group['local_base_frame']] + [self.joints[group['joints'][i]].find('child').get('link') for i in (1, 3, 4)] + [group['ee_frame']]
        Tref = np.eye(4) if frame == 'base_link' else np.linalg.inv(link_transform(self.model, q, frame))
        transforms = [Tref @ link_transform(self.model, q, link) for link in links]
        upper = Tref @ link_transform(self.model, q, self.joints[group['joints'][1]].find('child').get('link'))
        forearm = transforms[2]
        return {'frame_id': frame, 'links': links, 'points_mm': [(T[:3, 3]*1000).tolist() for T in transforms],
                'upper_arm_axis': upper[:3, 2].tolist(), 'forearm_axis': forearm[:3, 2].tolist()}

    def definition(self):
        q = {name: 0. for name in self.model.mapping}
        for part in ('l', 'r'):
            prefix = PARTS[part].prefix
            q.update({f'{prefix}_{i+1}': math.radians(v) for i, v in enumerate(self.config['targets_deg'][part])})
        return {**copy.deepcopy(self.config), 'model_sha256': self.model.sha256,
                'target_geometry': {part: self.geometry(q, part, 'body_link_5') for part in ('l', 'r')},
                'power_off_on_completion': True, 'max_segment_joint_deg': min(5, self.backend.settings.max_step_deg*.8),
                'collision_checked': False}

    def _unchanged(self, expected, tolerance=.2):
        s = self.backend.snapshot(); q = positions(s)
        if not s.get('ready') or not s.get('healthy'): raise ValueError('机器人反馈异常，禁止准备位动作')
        if set(q) != set(expected) or any(abs(q[n]-v) > math.radians(tolerance) for n, v in expected.items()):
            raise ValueError('预览后机器人姿态变化，请重新预览准备位路径')
        return s

    def preview(self, selection='both'):
        if selection not in ('l', 'r', 'both'): raise ValueError('请选择左臂、右臂或双臂')
        with self.lock:
            s = self.backend.snapshot(); q0 = positions(s)
            self._unchanged(q0)
            if s.get('state') not in (0, 1) or s.get('session_phase') != 0:
                raise ValueError('机器人尚未停稳或处于故障状态，禁止规划准备位')
            selected = ['l', 'r'] if selection == 'both' else [selection]
            # SDK/URDF agreement is checked on the measured start, before any power request.
            for part in selected:
                self.endpoint.measured(part)
                self._limits(part, s['parts'][part]['degrees'], s['parts'][part])
                self._limits(part, self.config['targets_deg'][part], s['parts'][part])
            q = q0.copy(); segments = []; stages = []
            limit = min(5, self.backend.settings.max_step_deg*.8)
            for part in selected:
                p = s['parts'][part]; names = p['names']; mount = PARTS[part].model_key
                initial = np.degrees([q[name] for name in names]); target = np.asarray(self.config['targets_deg'][part], dtype=float)
                stage = {'part': part, 'start_deg': initial.tolist(), 'target_deg': target.tolist(), 'segments': [],
                         'start_geometry': self.geometry(q, part)}
                def append(start, end, depth=0):
                    before = {**q, **dict(zip(names, np.radians(start)))}
                    after = {**q, **dict(zip(names, np.radians(end)))}
                    F0 = self.model.fk(before, mount)[0]; F1 = self.model.fk(after, mount)[0]
                    path = [self.model.fk({**before, **dict(zip(names, np.radians(start+alpha*(end-start))))}, mount)[0][:3, 3]*1000 for alpha in np.linspace(0, 1, 21)]
                    distance = float(np.linalg.norm(path[-1]-path[0]))
                    excursion = max(float(np.linalg.norm(point-path[0])) for point in path)
                    if distance > MAX_ENDPOINT_DISTANCE_MM or excursion > MAX_PATH_EXCURSION_MM:
                        if depth >= 8: raise ValueError('准备位路径无法满足分段位移限制')
                        middle = (start+end)/2
                        append(start, middle, depth+1); append(middle, end, depth+1); return
                    if len(segments) >= MAX_RESET_SEGMENTS: raise ValueError('准备位路径超过 128 段，请先点动靠近目标姿态')
                    segment = {'index': len(segments)+1, 'part': part, 'start_deg': start.tolist(), 'target_deg': end.tolist(),
                               'start_positions_rad': before, 'current': pose_data(F0, (0, 0, 0)), 'target': pose_data(F1, (0, 0, 0)),
                               'target_flange_T': F1.tolist(), 'joint_delta_deg': (end-start).tolist(),
                               'distance_mm': distance, 'tcp_path_mm': [point.tolist() for point in path]}
                    segments.append(segment); stage['segments'].append(segment)
                if max(abs(target-initial)) > .1:
                    count = math.ceil(max(abs(target-initial))/limit)
                    for i in range(count): append(initial+(target-initial)*i/count, initial+(target-initial)*(i+1)/count)
                    q.update(dict(zip(names, np.radians(target))))
                stage['target_geometry'] = self.geometry(q, part)
                stage['already_at_target'] = not bool(stage['segments']); stages.append(stage)
            self._unchanged(q0)
            plan = {'id': uuid4().hex, 'preset_id': self.config['id'], 'selection': selection, 'stages': stages,
                    'start_positions_rad': q0, 'expected_final_positions_rad': q, 'segment_count': len(segments),
                    'created_monotonic': time.monotonic(), 'expires_seconds': PREVIEW_SECONDS,
                    'execution_timeout_seconds': len(segments)*SEGMENT_TIMEOUT_SECONDS+60,
                    'model_sha256': self.model.sha256, 'max_segment_joint_deg': limit,
                    'max_segment_distance_mm': MAX_ENDPOINT_DISTANCE_MM, 'power_off_on_completion': True,
                    'collision_checked': False, 'motion': 'sequential_segmented_joint_ptp',
                    'note': '整条路径先检查，再依次执行左臂、右臂；每段实际到位后继续。完成后下电，保留控制租约。未做环境/自碰撞检测；腰部姿态会影响相对地面的水平程度。'}
            self.plans = {key: value for key, value in self.plans.items() if time.monotonic()-value['created_monotonic'] < PREVIEW_SECONDS}
            while len(self.plans) >= 16: self.plans.pop(next(iter(self.plans)))
            self.plans[plan['id']] = plan
            return copy.deepcopy(plan)

    def validate(self, ident, consume=False):
        with self.lock:
            plan = self.plans.get(ident)
            if not plan or time.monotonic()-plan['created_monotonic'] > PREVIEW_SECONDS:
                raise ValueError('准备位预览不存在或超过 45 秒，请重新预览')
            if plan['model_sha256'] != self.model.sha256: raise ValueError('准备位模型已变化，请重新预览')
            s = self._unchanged(plan['start_positions_rad'])
            for stage in plan['stages']:
                self._limits(stage['part'], stage['target_deg'], s['parts'][stage['part']])
            if consume: self.plans.pop(ident)
            return copy.deepcopy(plan)

    def execute(self, ident, speed, prepare_partition):
        b = self.backend; b.last_arm_reset_report = None
        b.check_abort(); plan = self.validate(ident, consume=True)
        report = {'plan': plan, 'plan_id': ident, 'phase': 'running', 'segment_count': plan['segment_count'], 'completed_segments': 0,
                  'current_segment': 0, 'current_part': None, 'segments': [], 'verified': False}
        b.last_arm_reset_report = report
        try:
            for stage in plan['stages']:
                part = stage['part']; report['current_part'] = part
                if not stage['segments']: continue
                b.check_abort(); self.endpoint.validate_segment_start(stage['segments'][0])
                prepare_partition(part)
                for segment in stage['segments']:
                    b.check_abort(); self.endpoint.validate_segment_start(segment); b.check_abort()
                    report['current_segment'] = segment['index']
                    b.emit('INFO', 'arm_reset', '执行手臂准备位分段', part=part, index=segment['index'], segments=plan['segment_count'])
                    feedback = b._execute_endpoint(segment, speed)
                    b.check_abort(); state, T, measured = self.endpoint.measured(part)
                    error = math.dist(measured['xyz_mm'], segment['target']['xyz_mm'])
                    rotation_error = angle(T, np.asarray(segment['target_flange_T']))
                    joint_error = max(abs(a-c) for a, c in zip(state['parts'][part]['degrees'], segment['target_deg']))
                    if error > 2 or rotation_error > .5 or joint_error > .3:
                        raise RuntimeError(f'准备位第 {segment["index"]} 段未实际到位：{joint_error:.3f}° / {error:.3f} mm / {rotation_error:.3f}°；剩余段已取消')
                    report['segments'].append({'index': segment['index'], 'part': part, 'verified': True,
                                               'joint_error_deg': joint_error, 'position_error_mm': error,
                                               'rotation_error_deg': rotation_error, 'joint_feedback': feedback})
                    report['completed_segments'] += 1
                    b.emit('INFO', 'arm_reset', '手臂准备位分段实际到位', part=part, index=segment['index'], joint_error_deg=joint_error)
            b.check_abort()
            self._unchanged(plan['expected_final_positions_rad'], .3)
            prepare_partition(None)
            b.check_abort()
            self._unchanged(plan['expected_final_positions_rad'], .3)
            report.update(phase='verified', verified=True, powered_mask=b.snapshot()['powered_mask'])
            return copy.deepcopy(report)
        except Exception as exc:
            report.update(phase='failed', error=str(exc), remaining_segments_cancelled=plan['segment_count']-report['completed_segments'])
            raise
        finally:
            report['recorded_at_unix'] = time.time()
            try:
                directory = ROOT / 'artifacts/arm_reset_moves'; directory.mkdir(parents=True, exist_ok=True)
                (directory / f'arm_reset_{time.time_ns()}.json').write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
            except Exception as exc: report['record_error'] = str(exc)
