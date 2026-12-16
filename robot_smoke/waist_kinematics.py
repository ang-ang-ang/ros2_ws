"""URDF-based five-joint body FK and vertical-lift planning.

FK uses only the standard library. IK imports scipy/numpy on the robot.
No ROS publishers or motion services are used by this module.
"""
import hashlib
import math
from pathlib import Path
import xml.etree.ElementTree as ET


def eye():
    return [[float(i == j) for j in range(4)] for i in range(4)]


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def rotation(axis, angle):
    norm = math.sqrt(sum(x*x for x in axis))
    if norm < 1e-12:
        raise ValueError('URDF has a zero rotation axis')
    x, y, z = [v / norm for v in axis]
    c, s, d = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    result = eye()
    for i, row in enumerate(((c+x*x*d, x*y*d-z*s, x*z*d+y*s),
                              (y*x*d+z*s, c+y*y*d, y*z*d-x*s),
                              (z*x*d-y*s, z*y*d+x*s, c+z*z*d))):
        result[i][:3] = row
    return result


class WaistModel:
    def __init__(self, path, max_lift_m=.10):
        if not math.isfinite(max_lift_m) or not 0 < max_lift_m <= .30:
            raise ValueError('Maximum lift must be >0 and <=0.30 m')
        self.max_lift_m = max_lift_m
        self.path = Path(path)
        self.sha256 = hashlib.sha256(self.path.read_bytes()).hexdigest()
        root = ET.parse(self.path).getroot()
        joints = {j.find('child').get('link'): j for j in root.findall('joint')}
        chain = []
        child = 'body_link_5'
        while child != 'base_link':
            joint = joints[child]
            chain.append(joint)
            child = joint.find('parent').get('link')
        self.chain = list(reversed(chain))
        self.moving = [j for j in self.chain if j.get('type') != 'fixed']
        expected = [f'body_joint_{i}' for i in range(1, 6)]
        if [j.get('name') for j in self.moving] != expected:
            raise ValueError('Expected body_joint_1..5 in base_link -> body_link_5 chain')
        if any(j.get('type') != 'revolute' for j in self.moving):
            raise ValueError('This controller requires five revolute body joints')
        self.lower = [math.degrees(float(j.find('limit').get('lower'))) for j in self.moving]
        self.upper = [math.degrees(float(j.find('limit').get('upper'))) for j in self.moving]

    @staticmethod
    def vector(element, field, default):
        return [float(x) for x in (element.get(field, default) if element is not None else default).split()]

    def fk(self, degrees):
        if len(degrees) != 5 or not all(math.isfinite(x) for x in degrees):
            raise ValueError('FK requires five finite body angles in degrees')
        result = eye()
        index = 0
        for joint in self.chain:
            origin = joint.find('origin')
            x, y, z = self.vector(origin, 'xyz', '0 0 0')
            roll, pitch, yaw = self.vector(origin, 'rpy', '0 0 0')
            transform = matmul(rotation([0, 0, 1], yaw), matmul(rotation([0, 1, 0], pitch), rotation([1, 0, 0], roll)))
            transform[0][3], transform[1][3], transform[2][3] = x, y, z
            result = matmul(result, transform)
            if joint.get('type') != 'fixed':
                axis = self.vector(joint.find('axis'), 'xyz', '1 0 0')
                result = matmul(result, rotation(axis, math.radians(degrees[index])))
                index += 1
        return result

    def plan_lift(self, start, height_m, lower, upper, guard=None):
        """Solve each 1-mm height increment, holding J4/J5; return a non-executable plan.

        A mathematical target may exist even when the measured start violates
        limits. Report that situation explicitly; never relax controller limits.
        """
        import numpy as np
        from scipy.optimize import least_squares
        from scipy.spatial.transform import Rotation
        if not math.isfinite(height_m) or not 0 < height_m <= self.max_lift_m:
            raise ValueError(f'Lift height must be >0 and <={self.max_lift_m:g} m')
        t0 = np.array(self.fk(start))
        goal_position = t0[:3, 3].copy()
        goal_rotation = t0[:3, :3].copy()
        start_violations = []
        for i, (value, lo, hi) in enumerate(zip(start, lower, upper)):
            if not lo <= value <= hi:
                start_violations.append({'joint': i+1, 'value_deg': value, 'lower_deg': lo, 'upper_deg': hi,
                                         'outside_by_deg': max(lo-value, value-hi)})
        points = []
        q = np.array(start[:3], dtype=float)
        for step in range(1, math.ceil(height_m/.001)+1):
            if guard:
                guard()
            dz = min(step*.001, height_m)
            position = goal_position + [0., 0., dz]
            def residual(candidate):
                transform = np.array(self.fk(list(candidate) + list(start[3:])))
                error_rotation = Rotation.from_matrix(goal_rotation.T @ transform[:3, :3]).as_rotvec()
                return np.r_[(transform[:3, 3] - position) * 100., error_rotation * 10.]
            solved = least_squares(residual, q, max_nfev=150, xtol=1e-12, ftol=1e-12, gtol=1e-12)
            q = solved.x
            full = list(q) + list(start[3:])
            actual = np.array(self.fk(full))
            position_error = float(np.linalg.norm(actual[:3, 3] - position))
            angle_error = float(np.linalg.norm(Rotation.from_matrix(goal_rotation.T @ actual[:3, :3]).as_rotvec()))
            if not solved.success or position_error > .0001 or angle_error > math.radians(.05):
                raise ValueError(f'No accurate continuous IK at height {dz:g} m: {position_error:g} m / {angle_error:g} rad')
            violations = [i+1 for i, (value, lo, hi) in enumerate(zip(full, lower, upper)) if not lo <= value <= hi]
            points.append({'height_m': dz, 'degrees': full, 'outside_soft_limits': violations,
                           'position_error_m': position_error, 'orientation_error_rad': angle_error})
        return {'height_m': height_m, 'model_sha256': self.sha256, 'start_deg': list(start),
                'start_position_m': list(t0[:3, 3]), 'target_position_m': list(goal_position + [0,0,height_m]),
                'start_outside_soft_limits': start_violations, 'points': points,
                'target_deg': points[-1]['degrees'],
                'executable': not start_violations and all(not p['outside_soft_limits'] for p in points)}

    def validate_recovery_ptp(self, plan, lower, upper, reference=None):
        """Verify a joint PTP moves only inward from a specifically confirmed parked pose.

        Does not change limits. The controller still has authority to reject
        the start. Joint interpolation is sampled at 0.5% intervals.
        """
        start, target = plan['start_deg'], plan['target_deg']
        if plan['model_sha256'] != self.sha256 or not 0 < plan['height_m'] <= .05 + 1e-9:
            raise ValueError('Recovery only permits this exact model and a lift <=5 cm')
        if plan['start_outside_soft_limits']:
            if reference is None or reference['model_sha256'] != self.sha256:
                raise ValueError('Recovery requires a confirmed parked reference for this URDF')
            if max(abs(a-b) for a,b in zip(start, reference['degrees'])) > .25:
                raise ValueError('Measured pose differs from confirmed parked reference by >0.25 deg')
            if any(x['joint'] > 3 or x['outside_by_deg'] > 4 for x in plan['start_outside_soft_limits']):
                raise ValueError('Only known parked J1..3 overshoots <=4 deg can be considered')
        if any(not lo <= q <= hi for q, lo, hi in zip(target, lower, upper)):
            raise ValueError('Final target is outside soft limits')
        if any(abs(target[i]-start[i]) > 1e-8 for i in (3,4)):
            raise ValueError('J4/J5 must be held')
        t0 = self.fk(start)
        last_violation = [max(lo-q, q-hi, 0) for q,lo,hi in zip(start,lower,upper)]
        last_z, max_xy, max_angle = t0[2][3], 0., 0.
        for index in range(201):
            q = [a + (b-a)*index/200 for a,b in zip(start,target)]
            violations = [max(lo-v,v-hi,0) for v,lo,hi in zip(q,lower,upper)]
            if any(v > old+1e-8 for v,old in zip(violations,last_violation)):
                raise ValueError('Recovery would increase a soft-limit violation')
            last_violation = violations
            t = self.fk(q)
            xy = math.hypot(t[0][3]-t0[0][3], t[1][3]-t0[1][3])
            trace = sum(t0[k][i]*t[k][i] for i in range(3) for k in range(3))
            angle = math.acos(max(-1.,min(1.,(trace-1)/2)))
            max_xy, max_angle = max(max_xy,xy),max(max_angle,angle)
            if t[2][3] < last_z - 1e-7 or xy > .002 or angle > math.radians(.05):
                raise ValueError('PTP is not a monotonic lift with preserved torso pose')
            last_z = t[2][3]
        return {'ptp_samples_checked': 201, 'max_lateral_deviation_m': max_xy,
                'max_orientation_deviation_rad': max_angle,
                'only_inward_recovery': True, 'controller_limits_modified': False}

    def split_lift_plan(self, plan, lower, upper, reference=None):
        """Validate the whole request, then split into PTPs of at most 5 cm.

        All segments are checked before power-on. Never execute a valid prefix
        of a request whose later endpoint or path is outside limits.
        """
        if not 0 < plan['height_m'] <= self.max_lift_m:
            raise ValueError(f'Each request must be >0 and <={self.max_lift_m*100:g} cm')
        parked = bool(plan['start_outside_soft_limits'])
        if parked and plan['height_m'] > .05:
            raise ValueError('Parked recovery remains limited to 5 cm; recover first, then request another lift')
        if not parked:
            invalid_index = next((i for i,p in enumerate(plan['points']) if p['outside_soft_limits']), None)
            if invalid_index is not None:
                invalid = plan['points'][invalid_index]
                checked_height = plan['points'][invalid_index-1]['height_m'] if invalid_index else 0.
                axes = '、'.join(f'J{i}' for i in invalid['outside_soft_limits'])
                raise ValueError(f"完整请求超出软限位：升高 {invalid['height_m']*100:.2f} cm 时，{axes} 超限；本次已检查的连续合法增量约 {checked_height*100:.2f} cm。未执行任何段，请减小 --height-cm。")
        segments = []
        previous_q = list(plan['start_deg'])
        previous_height = 0.
        for index, point in enumerate(plan['points']):
            delta = point['height_m'] - previous_height
            if delta < .05 - 1e-9 and index != len(plan['points']) - 1:
                continue
            segment = {'model_sha256': plan['model_sha256'], 'height_m': delta,
                       'start_height_m': previous_height, 'end_height_m': point['height_m'],
                       'start_deg': previous_q, 'target_deg': list(point['degrees']),
                       'start_outside_soft_limits': plan['start_outside_soft_limits'] if not segments else []}
            segment['checks'] = self.validate_recovery_ptp(segment, lower, upper, reference)
            segments.append(segment)
            previous_q = list(point['degrees'])
            previous_height = point['height_m']
        if not segments or abs(previous_height - plan['height_m']) > 1e-9:
            raise ValueError('Lift plan does not cover the complete requested height')
        return {'segment_count': len(segments), 'segments': segments,
                'max_segment_height_m': max(p['height_m'] for p in segments),
                'max_lateral_deviation_m': max(p['checks']['max_lateral_deviation_m'] for p in segments),
                'controller_limits_modified': False}
