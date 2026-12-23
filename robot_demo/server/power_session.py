"""Retain explicitly owned servo groups in WholeBody mode across UI commands.

No ROS imports: unit rigs exercise the actual ownership/cleanup implementation.
Power-on remains explicit and additive. Never adopt an externally powered group.
"""
import json
import time

from robot_smoke.joint_control_core import PARTS, plan_joint


class RetainedPowerSession:
    def __init__(self, robot):
        self.robot = robot
        self.enabled = False
        self.parts = frozenset()
        self.original_mode = None
        self.hold_positions = None

    @property
    def mask(self): return sum(PARTS[key].mask for key in self.parts)

    def configure(self, policy):
        if policy not in ('switch', 'retain'): raise ValueError('未知上电策略')
        if self.parts or self.robot.owned is not None: raise RuntimeError('上电策略只能在本会话全部下电后修改')
        self.enabled = policy == 'retain'

    def validate_status(self, status):
        if status.powered_mask != self.mask or status.robot_mode != 3 or status.profile != 1:
            raise RuntimeError('会话上电分区/模式已被外部更改：'
                               f'实际 mask={status.powered_mask}，会话 mask={self.mask}，'
                               f'mode={status.robot_mode}，profile={status.profile}')

    def write_watchdog(self):
        groups = [PARTS[key].group for key in PARTS if key in self.parts]
        path = self.robot.session_dir / 'session.json'; temp = path.with_suffix('.tmp')
        temp.write_text(json.dumps({'groups': groups, 'mask': self.mask}))
        temp.replace(path)

    def resume_after_exclusive(self, enabled):
        """Keep ownership if the legacy body lift could not confirm power-off."""
        try:
            if enabled and self.robot.owned is not None:
                self.parts = self.parts | {self.robot.owned}
                self.original_mode = self.robot.original_mode
                self.write_watchdog()
        finally: self.enabled = enabled

    def power_on(self, key):
        r = self.robot
        if r.readonly: raise RuntimeError('只读模式不会上电')
        status = r.healthy()
        if status.powered_mask != self.mask:
            raise RuntimeError('存在外部上电或会话所有权变化，禁止追加上电')
        if status.state not in ((0, 1) if self.parts else (0,)) or status.session_phase != 0:
            raise RuntimeError('追加上电前机器人必须停稳且会话空闲')
        if self.parts: self.validate_status(status)
        q = r.angles(key); lo, hi = r.limits(key)
        plan_joint(q, lo, hi, 1, '+0')
        if key in self.parts: return
        r.require_motion_heartbeat()
        r.start_watchdog()
        first = not self.parts
        if first: self.original_mode = status.robot_mode
        try:
            if first:
                # Prepare all profiles while unpowered: some runtimes lock them
                # once the first servo group is on. This does not power any group.
                r.call('set_robot_mode', 'SetRobotMode', robot_mode=3)
                for part in PARTS.values():
                    r.call('set_motion_profile', 'SetMotionProfile', part=part.part, profile=1)
            self.parts = self.parts | {key}; r.owned = key
            self.write_watchdog()  # arm ALL potentially powered groups before RPC
            r.call('power_change', 'PowerChange', accepted_codes=(0, -3), power_on=True, group=PARTS[key].group)
            deadline = time.monotonic()+4
            while r.get('/inex/system_status').powered_mask != self.mask:
                r.backend.check_abort()
                if time.monotonic() >= deadline: raise RuntimeError('追加上电掩码未确认；取消并清理全部会话分区')
                time.sleep(.02)
            self.guard(key)
        except BaseException as exc:
            try:
                self.power_off()
                if first and not self.parts and r.get('/inex/system_status').powered_mask == 0 and r.get('/inex/system_status').robot_mode != self.original_mode:
                    r.call('set_robot_mode', 'SetRobotMode', robot_mode=self.original_mode)
            except Exception as cleanup: raise RuntimeError(f'{exc}；上电失败清理异常：{cleanup}') from exc
            raise

    def power_off(self):
        r = self.robot
        if not self.parts: return
        errors = []
        try: r.stop()
        except Exception as exc: errors.append(str(exc))
        # A failed RPC for one group must not skip cleanup of the remaining ones.
        for key in list(PARTS):
            if key not in self.parts: continue
            try:
                r.call('power_change', 'PowerChange', accepted_codes=(0, -3), power_on=False, group=PARTS[key].group)
                deadline = time.monotonic()+4
                while r.get('/inex/system_status').powered_mask & PARTS[key].mask:
                    if time.monotonic() >= deadline: raise RuntimeError(f'{PARTS[key].label} 下电反馈未确认')
                    time.sleep(.02)
                self.parts = self.parts - {key}
                r.owned = next((p for p in PARTS if p in self.parts), None)
                self.write_watchdog()
            except Exception as exc: errors.append(f'{PARTS[key].label}: {exc}')
        if not self.parts and r.get('/inex/system_status').powered_mask == 0 and self.original_mode is not None:
            try: r.call('set_robot_mode', 'SetRobotMode', robot_mode=self.original_mode)
            except Exception as exc: errors.append(str(exc))
        if errors: raise RuntimeError('多分区清理异常：'+'; '.join(errors))

    def guard(self, key, baseline=None, target=None, axis=None):
        r = self.robot; status = r.healthy()
        if key not in self.parts: raise RuntimeError('所选分区尚未由本会话上电')
        self.validate_status(status)
        if r.watch is None or r.watch.poll() is not None: raise RuntimeError('独立看门狗失效')
        if baseline is not None:
            for i, (q, start, end) in enumerate(zip(r.angles(key), baseline, target)):
                lo, hi = sorted((start, end))
                if not lo-.75 <= q <= hi+.75: raise RuntimeError(f'第 {i+1} 轴偏离预期轨迹超过 0.75°')
        for other, expected in (self.hold_positions or {}).items():
            if max(abs(a-b) for a, b in zip(r.angles(other), expected)) > .25:
                raise RuntimeError(f'非控制分区 {PARTS[other].label} 反馈变化超过 0.25°，停止本次动作')
        r.renew_motion_heartbeat()
