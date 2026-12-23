"""Pure validation and metadata for the iNex manual controller (no ROS imports)."""
from dataclasses import dataclass
import math
import time


@dataclass(frozen=True)
class Part:
    key: str
    label: str
    part: int
    mode: int
    group: int
    mask: int
    prefix: str
    capacity: int
    model_key: str
    goal_field: str


PARTS = {
    'l': Part('l', '左臂', 1, 0, 1, 1, 'left', 7, 'left', 'joint_left_arm'),
    'r': Part('r', '右臂', 2, 1, 2, 2, 'right', 7, 'right', 'joint_right_arm'),
    'h': Part('h', '头部', 3, 5, 4, 8, 'head', 6, 'head', 'joint_head'),
    'b': Part('b', '腰部/躯干', 0, 4, 3, 4, 'body', 6, 'body', 'joint_body'),
}


def watchdog_groups(state):
    """Read both legacy single-group and retained multi-group ownership records.

    Group 0 (ALL) is deliberately excluded: cleanup must stay within ownership.
    """
    groups = state.get('groups')
    if groups is None: groups = [] if state.get('group') is None else [state['group']]
    if not isinstance(groups, list) or any(type(g) is not int or g not in (1, 2, 3, 4) for g in groups):
        raise ValueError('看门狗上电组记录无效')
    groups = sorted(set(groups)); masks = {part.group: part.mask for part in PARTS.values()}
    if 'mask' in state and state['mask'] != sum(masks[group] for group in groups):
        raise ValueError('看门狗上电组与掩码不一致')
    return groups


def cleanup_watchdog_groups(state, request_once):
    """Try every recorded group twice, including after a transport exception."""
    groups = watchdog_groups(state); errors = []
    if not groups: return errors
    requests = [('stop_motion', 'StopMotion', {})] + [
        ('power_change', 'PowerChange', {'power_on': False, 'group': group}) for group in groups]
    for attempt in range(2):
        for name, typ, fields in requests:
            try: request_once(name, typ, fields, attempt)
            except Exception as exc: errors.append(f'{attempt} {name} {fields}: {exc}')
    return errors


def finite_number(value):
    number = float(value)
    if not math.isfinite(number):
        raise ValueError('必须输入有限数字，不能是 NaN/Inf。')
    return number


def validate_speed(value):
    speed = finite_number(value)
    if not 0 < speed <= 0.05:
        raise ValueError('手动速度比例必须大于 0 且不超过 0.05（5%）。')
    return speed


def validate_opening(value):
    opening = finite_number(value)
    if not 0 <= opening <= 100:
        raise ValueError('夹爪开口必须在 0～100%，0 闭合，100 张开。')
    return float(round(opening))


def joint_names(feedback_names, model_names, prefix, dof):
    """Match exact model names or the driver's documented fallback; never guess offsets."""
    if len(model_names) == dof and all(n in feedback_names for n in model_names):
        return list(model_names)
    fallback = [f'{prefix}_{i+1}' for i in range(dof)]
    if all(n in feedback_names for n in fallback):
        return fallback
    raise ValueError(f'{prefix}: 无法可靠匹配有效关节名，拒绝按数组偏移猜测。')


def plan_joint(current, lower, upper, axis, expression, max_step=2.0):
    """1-based axis, degrees, expression '=absolute' or '+/-increment'."""
    if not current or len(current) != len(lower) or len(current) != len(upper):
        raise ValueError('反馈轴数和软限位轴数不一致。')
    if isinstance(axis, bool) or not 1 <= axis <= len(current):
        raise ValueError(f'关节编号应为 1～{len(current)}。')
    max_step = finite_number(max_step)
    if not 0 < max_step <= 10:
        raise ValueError('单次角度上限必须大于 0 且不超过 10°。')
    values = [finite_number(x) for x in current]
    lows, highs = [finite_number(x) for x in lower], [finite_number(x) for x in upper]
    for i, (value, lo, hi) in enumerate(zip(values, lows, highs), 1):
        if lo >= hi:
            raise ValueError(f'第 {i} 轴软限位无效 [{lo}, {hi}]。')
        if not lo <= value <= hi:
            raise ValueError(f'第 {i} 轴当前反馈 {value:.3f}° 超出软限位 [{lo:.3f}, {hi:.3f}]；请先核实限位/零点配置，禁止自动回限位。')
    expression = expression.strip()
    if expression.startswith('='):
        target = finite_number(expression[1:])
    elif expression.startswith(('+', '-')):
        target = values[axis-1] + finite_number(expression)
    else:
        raise ValueError('角度格式：+1、-0.5 或 =20（负绝对角度写 =-20）。')
    if abs(target - values[axis-1]) > max_step + 1e-9:
        raise ValueError(f'单次变化超过 {max_step:g}°，请分步调整。')
    if not lows[axis-1] <= target <= highs[axis-1]:
        raise ValueError(f'目标 {target:.3f}° 超出软限位 [{lows[axis-1]:.3f}, {highs[axis-1]:.3f}]。')
    values[axis-1] = target
    return values


class EndpointTimeout(TimeoutError):
    """Feedback did not converge; retain measurements for the API and logs."""
    def __init__(self, metrics):
        self.metrics = dict(metrics)
        message = (f"等待实际反馈到位超时：最大关节误差 {metrics['maximum_joint_error_deg']:.3f}°"
                   f"（要求 ≤{metrics['joint_tolerance_deg']:.3f}°）")
        if metrics.get('height_error_m') is not None:
            message += (f"；实际累计升高 {metrics['measured_lift_m']*100:.3f} cm，"
                        f"目标 {metrics['target_lift_m']*100:.3f} cm，"
                        f"高度误差 {metrics['height_error_m']*1000:.2f} mm"
                        f"（要求 ≤{metrics['height_tolerance_m']*1000:.2f} mm）")
        super().__init__(message+'；剩余段已取消。')


def wait_for_endpoint(read_angles, target, guard, timeout, *, height=None, target_height=None,
                      on_sample=None, joint_tolerance=.3, height_tolerance=.002,
                      stable_seconds=.4, stable_jitter_deg=.01,
                      clock=time.monotonic, sleep=time.sleep):
    """An action result is only one condition. Require fresh measured convergence.

    `guard` must reject stale feedback, cancellation, mode changes and faults.
    No commands are resent. Joint and height errors must remain in tolerance,
    with a stable encoder window, before another segment can be submitted.
    Injectable time makes delayed/early results and cancellation deterministic.
    """
    target = [finite_number(x) for x in target]
    if not target or not math.isfinite(timeout) or timeout < 0:
        raise ValueError('Invalid endpoint target or timeout')
    if height is not None and target_height is None:
        raise ValueError('Height target is required')
    start = clock()
    stable_since = None
    minimum = maximum = None
    while True:
        guard()
        q = [finite_number(x) for x in read_angles()]
        if len(q) != len(target):
            raise ValueError('Endpoint feedback axis count changed')
        now = clock()
        error = max(abs(a-b) for a,b in zip(q,target))
        measured = finite_number(height(q)) if height is not None else None
        height_error = abs(measured-target_height) if height is not None else None
        within = error <= joint_tolerance and (height_error is None or height_error <= height_tolerance)
        if within:
            if stable_since is None:
                stable_since, minimum, maximum = now, list(q), list(q)
            else:
                minimum = [min(a,b) for a,b in zip(minimum,q)]
                maximum = [max(a,b) for a,b in zip(maximum,q)]
                if max(b-a for a,b in zip(minimum,maximum)) > stable_jitter_deg:
                    stable_since, minimum, maximum = now, list(q), list(q)
        else:
            stable_since = None
        stable_for = now-stable_since if stable_since is not None else 0.
        settled = within and stable_for >= stable_seconds
        metrics = dict(measured_deg=q, maximum_joint_error_deg=error,
                       joint_tolerance_deg=joint_tolerance, measured_lift_m=measured,
                       target_lift_m=target_height, height_error_m=height_error,
                       height_tolerance_m=height_tolerance, feedback_wait_s=now-start,
                       stable_for_s=stable_for, phase='verified' if settled else 'settling' if within else 'waiting_feedback',
                       endpoint_verified=settled)
        if on_sample: on_sample(dict(metrics))
        if settled: return metrics
        if now-start >= timeout: raise EndpointTimeout(metrics)
        sleep(min(.02,max(0.,timeout-(now-start))))
