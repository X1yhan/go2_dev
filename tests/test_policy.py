import tempfile
from pathlib import Path
import unittest
import numpy as np
from arm_bench.policy import validate_action, EpisodeWriter

class PolicyTests(unittest.TestCase):
    def test_action_contract(self):
        limits=[(-2.,2.)]*7; state=[0.]*7+[.06]
        self.assertEqual(validate_action([.05]*7+[.07],state,limits)[-1],.07)
        for a in ([0.]*7,[0.]*7+[float('nan')],[.5]*7+[.07],[0.]*7+[.2]):
            with self.subTest(a=a), self.assertRaises(ValueError): validate_action(a,state,limits)
        with self.assertRaises(ValueError): validate_action([.05]*7+[.07],state,[(-.01,.01)]*7)
    def test_episode_records_observed_and_commanded_state(self):
        with tempfile.TemporaryDirectory() as d:
            w=EpisodeWriter(Path(d)/'episode', '抓蓝方块')
            w.append(1., np.zeros((8,8,3),np.uint8), np.ones((8,8),np.float32), [0.]*7+[.06], [.01]*7+[.05])
            with self.assertRaises(ValueError):
                w.append(.5,np.zeros((8,8,3),np.uint8),np.ones((8,8)),[0.]*8,[0.]*8)
            data=np.load(Path(d)/'episode/000000.npz')
            self.assertAlmostEqual(float(data['action'][0]),.01)
            self.assertEqual(data['rgb'].shape,(8,8,3))
            self.assertIn('抓蓝方块',(Path(d)/'episode/manifest.json').read_text())
    def test_demonstration_resampling_rejects_gaps(self):
        from arm_bench.policy import resample_indices
        self.assertEqual(resample_indices([0.,.1,.2],10),[0,1,2])
        with self.assertRaises(ValueError): resample_indices([0.,.1,2.],10)

    def test_action_respects_physical_minimum_aperture(self):
        with self.assertRaises(ValueError):
            validate_action([0.] * 8, [0.] * 7 + [.04], [(-2., 2.)] * 7,
                            min_aperture=.006)
