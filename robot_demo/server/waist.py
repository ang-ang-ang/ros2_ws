"""Shared whole-request lift planning. No parked recovery or limit expansion."""
from pathlib import Path
from robot_smoke.waist_kinematics import WaistModel


class WaistPlanner:
    def __init__(self, path):
        self.model = WaistModel(Path(path), max_lift_m=.30)
        self.origin = None
        self.report = None
        self.active = False
        self.last_lift_cm = None

    def plan(self, q, lower, upper, height_cm, guard=None):
        if not 1 <= height_cm <= 30:
            raise ValueError('抬升高度应为 1～30 cm')
        if any(not lo <= value <= hi for value, lo, hi in zip(q, lower, upper)):
            raise ValueError('躯干当前反馈超限；网页不自动执行最低停靠位恢复，请先使用已确认的停靠恢复流程')
        try:
            plan = self.model.plan_lift(q, height_cm/100, lower, upper, guard=guard)
            checks = self.model.split_lift_plan(plan, lower, upper)
        except ValueError as exc:
            raise ValueError('完整抬升路径校验未通过，本次不会执行任何段；请减小抬升量。'+str(exc)) from exc
        return plan, checks

    def summary(self, plan, checks):
        return {'height_cm': plan['height_m']*100, 'start_deg': plan['start_deg'],
                'target_deg': plan['target_deg'], 'segment_count': checks['segment_count'],
                'max_segment_cm': checks['max_segment_height_m']*100,
                'start_height_cm': plan['start_position_m'][2]*100,
                'target_height_cm': plan['target_position_m'][2]*100,
                'executable': plan['executable'], 'controller_limits_modified': False}

    def state(self, q):
        report = self.report or {}
        checks = report.get('trajectory_checks', {})
        motions = report.get('motions', [])
        current = self.model.fk(q)[2][3]*100
        return {'available': True, 'height_cm': current, 'source': 'URDF/FK，相对基座坐标',
                'active': self.active, 'requested_cm': report.get('height_cm'),
                'completed_segments': sum(bool(motion.get('endpoint_verified')) for motion in motions),
                'segment_phase': motions[-1].get('phase') if motions else None,
                'total_segments': checks.get('segment_count', 0),
                'current_lift_cm': current-self.origin if self.active and self.origin is not None else self.last_lift_cm}
