"""Offline tests for command planning; never imports ROS or talks to hardware."""
import contextlib
import io
import unittest
from unittest.mock import patch

from joint_control_core import PARTS, joint_names, plan_joint, validate_opening, validate_speed
from manual_joint_control import interactive, Robot


class PlanningTests(unittest.TestCase):
    def test_one_joint_changes_and_input_is_not_mutated(self):
        q = [10., -20., 30.]
        self.assertEqual(plan_joint(q, [-90]*3, [90]*3, 2, '+0.5'), [10., -19.5, 30.])
        self.assertEqual(q, [10., -20., 30.])
        self.assertEqual(plan_joint(q, [-90]*3, [90]*3, 2, '=-21'), [10., -21., 30.])

    def test_no_jump_to_absolute_target(self):
        with self.assertRaisesRegex(ValueError, '单次变化'):
            plan_joint([10], [-90], [90], 1, '=30')

    def test_all_selected_partition_axes_must_start_within_limits(self):
        with self.assertRaisesRegex(ValueError, '第 2 轴当前反馈'):
            plan_joint([0, 100], [-90]*2, [90]*2, 1, '+1')

    def test_soft_limit_crossing_rejected(self):
        with self.assertRaisesRegex(ValueError, '目标'):
            plan_joint([89], [-90], [90], 1, '+2')

    def test_padding_axes_are_not_selectable(self):
        for axis in (0, 4):
            with self.assertRaisesRegex(ValueError, '关节编号'):
                plan_joint([0]*3, [-90]*3, [90]*3, axis, '+1')

    def test_non_finite_inputs_and_limits_rejected(self):
        for expression in ('=nan', '+inf', '-inf'):
            with self.assertRaises(ValueError):
                plan_joint([0], [-90], [90], 1, expression)
        with self.assertRaises(ValueError):
            plan_joint([float('nan')], [-90], [90], 1, '+1')

    def test_speed_and_gripper_ranges(self):
        self.assertEqual(validate_speed('.02'), .02)
        self.assertEqual(validate_opening('80'), 80)
        for number in (0, .06, 'nan', 'inf'):
            with self.assertRaises(ValueError):
                validate_speed(number)
        for number in (-1, 101, 'nan'):
            with self.assertRaises(ValueError):
                validate_opening(number)

    def test_names_never_guessed_by_array_position(self):
        self.assertEqual(joint_names(['head_1', 'head_2', 'head_3', 'head_4'], ['x','y','z'], 'head', 3), ['head_1','head_2','head_3'])
        with self.assertRaises(ValueError):
            joint_names(['a','b','c'], ['x','y','z'], 'head', 3)


class FakeReadOnly:
    readonly = True
    owned = None
    dof = {'l': 7, 'r': 7, 'h': 3, 'b': 5}
    names = {key: [f'{part.prefix}_{i+1}' for i in range(dof)] for (key, part), dof in zip(PARTS.items(), (7,7,3,5))}

    def angles(self, key):
        return [0.] * self.dof[key]

    def limits(self, key):
        return [-90.] * self.dof[key], [90.] * self.dof[key]

    def get(self, *args):
        raise RuntimeError('no gripper feedback')


class MenuTests(unittest.TestCase):
    def test_unpowered_joint_command_explains_required_on_command(self):
        class Unpowered:
            owned = None
            def healthy(self): return object()
        with self.assertRaisesRegex(RuntimeError, '请先输入 on'):
            Robot.guard(Unpowered(), 'b')

    def test_readonly_previews_all_joint_groups_and_both_grippers(self):
        commands = ['l','j 7','+1','r','j 7','-0.5','h','j 3','=1','b','j 5','+1','gl','show','gr','show','q']
        output = io.StringIO()
        with patch('builtins.input', side_effect=commands), contextlib.redirect_stdout(output):
            interactive(FakeReadOnly(), .02, 2)
        self.assertEqual(output.getvalue().count('[只读预览，无指令下发]'), 4)
        self.assertIn('左夹爪', output.getvalue())
        self.assertIn('右夹爪', output.getvalue())

    def test_extra_on_argument_cannot_accidentally_power_selected_part(self):
        output = io.StringIO()
        with patch('builtins.input', side_effect=['on h','q']), contextlib.redirect_stdout(output):
            interactive(FakeReadOnly(), .02, 2)
        self.assertIn('不接受额外参数', output.getvalue())

    def test_power_on_checks_limits_before_watchdog_or_mutation(self):
        class FakeBadBody:
            readonly = False
            owned = None
            def healthy(self):
                from types import SimpleNamespace
                return SimpleNamespace(state=0, powered_mask=0)
            def angles(self, key): return [1.]
            def limits(self, key): return [-36.], [0.]
            def start_watchdog(self): raise AssertionError('must not arm')
        with self.assertRaisesRegex(ValueError, '超出软限位'):
            Robot.power_on(FakeBadBody(), 'b')


if __name__ == '__main__':
    unittest.main()
