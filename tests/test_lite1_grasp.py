"""Grasp confirmation uses feedback, with no hardware and a deterministic clock."""
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'examples/basic'))
import lite1_cpp as cpp


class GraspTests(unittest.TestCase):
    def setUp(self):
        self.cfg=json.loads((ROOT/'config/lite1_pick_place.json').read_text())
        self.cfg.update(hand_timeout_s=3, grasp_wait_s=.2, grasp_stable_s=.5,
                        grasp_stable_angle_deg=1, grasp_min_current_pct=3,
                        thumb_hold_current_pct=30)
        self.cfg['grasp_currents_pct']={n:20 for n in cpp.FLEXORS}
        self.cfg['open_angles_deg']['THUMB_TMC_AA']=75
        self.now=0
        self.phase=False
        self.hand=cpp.CppHand.__new__(cpp.CppHand)
        self.hand.cfg=self.cfg
        self.hand.expected_modes={n:0 for n in cpp.JOINT_LIMITS}
        self.hand.prepared_pose=dict(self.cfg['open_angles_deg'])
        self.sample=self.good_sample
        self.hand.request=Mock(side_effect=self.request)

    def good_sample(self):
        return {'enabled':1,'fault':False,'joints':{
            n:{'angle':75 if n=='THUMB_TMC_AA' else 25,'current':20,'state':1,
               'mode':0 if n=='THUMB_TMC_AA' else 2,'error':0}
            for n in cpp.JOINT_LIMITS}}

    def request(self, action, **fields):
        if action=='grasp':
            self.phase=True
            return {'ok':True}
        data=self.sample()
        if not self.phase:
            for n,joint in data['joints'].items():
                joint.update(mode=0,angle=self.cfg['open_angles_deg'][n])
        return data

    def sleep(self, seconds):
        self.now+=seconds

    def run_grasp(self):
        with patch.object(cpp.time,'monotonic',side_effect=lambda:self.now), \
                patch.object(cpp.time,'sleep',side_effect=self.sleep):
            self.hand.move('grasp')

    def test_waits_for_continuous_angle_stability_after_motion(self):
        def sample():
            data=self.good_sample()
            if self.now<1.5:
                data['joints']['FF_MCP']['angle']=25+10*(int(self.now*20)%2)
            return data
        self.sample=sample
        self.run_grasp()
        self.assertGreaterEqual(self.now,1.95)
        self.assertLess(self.now,3)

    def test_thumb_drift_blocks_lift_and_reports_target_actual_and_current(self):
        def sample():
            data=self.good_sample(); data['joints']['THUMB_TMC_AA']['angle']=60
            return data
        self.sample=sample
        with self.assertRaises(TimeoutError) as error:
            self.run_grasp()
        for field in ('THUMB_TMC_AA','75','60','current'):
            self.assertIn(field,str(error.exception))

    def test_zero_current_is_not_a_stable_grasp(self):
        def sample():
            data=self.good_sample(); data['joints']['FF_MCP']['current']=0
            return data
        self.sample=sample
        with self.assertRaisesRegex(TimeoutError,'FF_MCP'):
            self.run_grasp()

    def test_thumb_hold_limit_does_not_change_flexor_current_targets(self):
        self.run_grasp()
        sent=next(c.kwargs for c in self.hand.request.call_args_list if c.args==('grasp',))
        self.assertEqual(sent['hand_current'],30)
        self.assertEqual(set(sent['grasp_currents_pct'].values()),{20})
        self.assertEqual(self.cfg['hand_current'],20)

    def test_thumb_drift_during_transport_is_rejected(self):
        self.run_grasp()
        def sample():
            data=self.good_sample();data['joints']['THUMB_TMC_AA']['angle']=60
            return data
        self.sample=sample
        with self.assertRaisesRegex(RuntimeError,'THUMB_TMC_AA'):
            self.hand.status()

    def test_explicit_release_is_allowed_after_thumb_drift(self):
        self.run_grasp()
        opened=False
        def request(action,**fields):
            nonlocal opened
            if action=='open':
                opened=True
                return {'ok':True}
            data=self.good_sample()
            if opened:
                for n,joint in data['joints'].items():
                    joint.update(mode=0,angle=self.cfg['open_angles_deg'][n])
            else:
                data['joints']['THUMB_TMC_AA']['angle']=60
            return data
        self.hand.request=Mock(side_effect=request)
        with patch.object(cpp.time,'monotonic',side_effect=lambda:self.now), \
                patch.object(cpp.time,'sleep',side_effect=self.sleep):
            self.hand.move('open')
        self.assertTrue(opened)
        self.assertTrue(all(mode==0 for mode in self.hand.expected_modes.values()))

    def test_open_waits_until_overshoot_has_settled(self):
        self.cfg.update(open_stable_s=.5,open_stable_angle_deg=1.0)
        def request(action,**fields):
            if action=='open':
                return {'ok':True}
            data=self.good_sample()
            for n,j in data['joints'].items():
                j.update(mode=0,angle=self.cfg['open_angles_deg'][n])
            # Initially crosses the target, then overshoots, finally settles.
            if .1 <= self.now < 1.0:
                data['joints']['THUMB_TMC_AA']['angle']=78.1
            return data
        self.hand.request=Mock(side_effect=request)
        with patch.object(cpp.time,'monotonic',side_effect=lambda:self.now), \
                patch.object(cpp.time,'sleep',side_effect=self.sleep):
            self.hand.move('open')
        self.assertGreaterEqual(self.now,1.5)
        sent=next(c.kwargs for c in self.hand.request.call_args_list if c.args==('open',))
        self.assertEqual(sent['open_angles_deg']['THUMB_TMC_AA'],75)
        self.assertEqual(self.hand.prepared_pose['THUMB_TMC_AA'],75)

    def test_sustained_open_offset_does_not_become_new_target(self):
        def request(action,**fields):
            if action=='open':
                return {'ok':True}
            data=self.good_sample()
            for n,j in data['joints'].items():
                j.update(mode=0,angle=self.cfg['open_angles_deg'][n])
            data['joints']['THUMB_TMC_AA']['angle']=78.1
            return data
        self.hand.request=Mock(side_effect=request)
        with patch.object(cpp.time,'monotonic',side_effect=lambda:self.now), \
                patch.object(cpp.time,'sleep',side_effect=self.sleep), self.assertRaisesRegex(TimeoutError,'78.1'):
            self.hand.move('open')
        self.assertEqual(self.cfg['open_angles_deg']['THUMB_TMC_AA'],75)

    def test_invalid_feedback_resets_entire_stability_window(self):
        stability=cpp.GraspStability(self.cfg)
        joints=self.good_sample()['joints']
        self.assertFalse(stability.update(0,joints,True))
        self.assertFalse(stability.update(.4,joints,True))
        self.assertFalse(stability.update(.45,joints,False))
        self.assertFalse(stability.update(.5,joints,True))
        self.assertFalse(stability.update(.9,joints,True))
        self.assertTrue(stability.update(1.0,joints,True))

    def test_invalid_hold_or_stability_parameters_are_rejected(self):
        for key,value in [('thumb_hold_current_pct',101),('grasp_stable_s',3),
                          ('grasp_stable_angle_deg',0),('grasp_min_current_pct',21)]:
            with self.subTest(key=key),self.assertRaises(ValueError):
                cpp.validate_hand_config(dict(self.cfg,**{key:value}),grasp=True)

    def test_mode_mismatch_diagnostic_names_failed_joint(self):
        def sample():
            data=self.good_sample();data['joints']['MF_MCP']['mode']=0
            return data
        self.sample=sample
        with self.assertRaisesRegex(TimeoutError,'MF_MCP'):
            self.run_grasp()


if __name__=='__main__':
    unittest.main()
