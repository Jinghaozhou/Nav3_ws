import sys
from pathlib import Path
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from analyze_braking import estimate_trials

class BrakingTests(unittest.TestCase):
    def test_one_stop_does_not_authorize_calibration(self):
        poses = [(i*.1, .075*min(i,10), 0.) for i in range(30)]
        commands = [(0.,.75,0.,0.),(1.,0.,0.,0.)]
        r = estimate_trials(poses, commands)
        self.assertEqual(r['valid_trial_count'],1)
        self.assertFalse(r['calibration_usable'])
        self.assertIsNone(r['suggested_deceleration_mps2'])
    def test_pose_jump_invalidates_a_stop_trial(self):
        poses = [(i*.1,.05*i,0.) for i in range(10)]+[(1.,100.,0.),(1.1,100.,0.),(1.2,100.,0.)]
        r = estimate_trials(poses,[(0.,.5,0.,0.),(.91,0.,0.,0.)])
        self.assertEqual(r['valid_trial_count'],0)
    def test_odometry_gap_cannot_be_used_as_a_fast_stop(self):
        poses = [(i*.1,.05*i,0.) for i in range(10)]+[(2.,.5,0.),(2.1,.5,0.),(2.2,.5,0.),(2.3,.5,0.)]
        r = estimate_trials(poses,[(0.,.5,0.,0.),(.91,0.,0.,0.)])
        self.assertEqual(r['valid_trial_count'],0)
    def test_turning_is_not_a_braking_trial(self):
        poses = [(i*.1,.05*min(i,10),0.)for i in range(30)]
        r = estimate_trials(poses,[(0.,.5,0.,0.),(1.,0.,0.,.5)])
        self.assertEqual(r['trials'],[])
