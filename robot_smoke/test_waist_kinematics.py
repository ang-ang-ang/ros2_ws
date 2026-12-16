"""Checks against this robot's exported URDF and independently recorded 5-cm IK."""
import copy
import json
import math
from pathlib import Path
import unittest

from waist_kinematics import WaistModel


class WaistTests(unittest.TestCase):
    def setUp(self):
        self.model=WaistModel(Path(__file__).parent/'artifacts/waist_diagnosis/robot.urdf')
        self.start=[1.333465576171875,3.181915283203125,-8.7945556640625,1.494140625,.0652313232421875]
        self.target=[-.1675835528840339,-4.511229783259046,-2.6024597266562375,*self.start[3:]]
        self.lower=[-36,-94,-5,-20,-165]
        self.upper=[0,0,88,20,165]
        self.plan={'model_sha256':self.model.sha256,'height_m':.05,'start_deg':self.start,'target_deg':self.target,
                   'start_outside_soft_limits':[{'joint':i+1,'outside_by_deg':max(lo-q,q-hi,0)}
                                               for i,(q,lo,hi) in enumerate(zip(self.start,self.lower,self.upper)) if not lo<=q<=hi]}
        self.reference={'model_sha256':self.model.sha256,'degrees':self.start}

    def test_five_cm_endpoint_preserves_torso_pose(self):
        a,b=self.model.fk(self.start),self.model.fk(self.target)
        self.assertAlmostEqual(b[2][3]-a[2][3],.05,places=8)
        for i in range(3):
            for j in range(3):self.assertAlmostEqual(a[i][j],b[i][j],places=8)
        for i in (0,1):self.assertAlmostEqual(a[i][3],b[i][3],places=8)

    def test_recovery_requires_operator_confirmed_parked_reference(self):
        with self.assertRaisesRegex(ValueError,'confirmed parked'):
            self.model.validate_recovery_ptp(self.plan,self.lower,self.upper)

    def test_checked_path_lifts_monotonically_without_widening_limits(self):
        result=self.model.validate_recovery_ptp(self.plan,self.lower,self.upper,self.reference)
        self.assertLess(result['max_lateral_deviation_m'],.001)
        self.assertFalse(result['controller_limits_modified'])

    def test_pose_change_and_model_change_block_recovery(self):
        ref=copy.deepcopy(self.reference);ref['degrees']=list(self.start);ref['degrees'][0]+=.3
        with self.assertRaises(ValueError):self.model.validate_recovery_ptp(self.plan,self.lower,self.upper,ref)
        ref['model_sha256']='wrong'
        with self.assertRaises(ValueError):self.model.validate_recovery_ptp(self.plan,self.lower,self.upper,ref)

    def test_invalid_endpoint_and_torso_twist_block_recovery(self):
        plan=copy.deepcopy(self.plan);plan['target_deg'][0]=1
        with self.assertRaises(ValueError):self.model.validate_recovery_ptp(plan,self.lower,self.upper,self.reference)
        plan=copy.deepcopy(self.plan);plan['target_deg'][3]+=.1
        with self.assertRaises(ValueError):self.model.validate_recovery_ptp(plan,self.lower,self.upper,self.reference)


class SegmentedLiftTests(unittest.TestCase):
    def setUp(self):
        self.model=WaistModel(Path(__file__).parent/'artifacts/waist_diagnosis/robot.urdf')
        fixture=Path(__file__).parent/'artifacts/waist_diagnosis/plan_10cm_segmented.json'
        self.plan=json.loads(fixture.read_text())['plan']
        self.lower=[-36,-94,-5,-20,-165]
        self.upper=[0,0,88,20,165]

    def test_ten_cm_uses_two_continuous_five_cm_segments(self):
        result=self.model.split_lift_plan(self.plan,self.lower,self.upper)
        a,b=result['segments']
        self.assertEqual(result['segment_count'],2)
        self.assertAlmostEqual(a['height_m'],.05)
        self.assertAlmostEqual(b['height_m'],.05)
        self.assertEqual(b['start_deg'],a['target_deg'])
        self.assertEqual(b['target_deg'],self.plan['target_deg'])

    def test_later_invalid_point_rejects_the_whole_request_before_first_segment(self):
        from unittest.mock import patch
        plan=copy.deepcopy(self.plan)
        plan['points'][-1]['outside_soft_limits']=[1]
        with patch.object(self.model,'validate_recovery_ptp',side_effect=AssertionError('must not validate even the first segment')):
            with self.assertRaisesRegex(ValueError,'完整请求超出软限位'):
                self.model.split_lift_plan(plan,self.lower,self.upper)

    def test_partial_last_segment_covers_exact_requested_height(self):
        plan=copy.deepcopy(self.plan)
        plan['height_m']=.073
        plan['points']=[p for p in plan['points'] if p['height_m']<=.073+1e-10]
        plan['target_deg']=plan['points'][-1]['degrees']
        result=self.model.split_lift_plan(plan,self.lower,self.upper)
        self.assertAlmostEqual(result['segments'][-1]['height_m'],.023)
        self.assertAlmostEqual(result['segments'][-1]['end_height_m'],.073)

    def test_parked_recovery_limit_is_not_increased_with_normal_lift_limit(self):
        plan=copy.deepcopy(self.plan)
        plan['start_outside_soft_limits']=[{'joint':1,'outside_by_deg':1}]
        with self.assertRaisesRegex(ValueError,'Parked recovery remains limited to 5 cm'):
            self.model.split_lift_plan(plan,self.lower,self.upper)


if __name__=='__main__':unittest.main()
