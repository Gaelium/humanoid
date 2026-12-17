from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock
import numpy as np

from cx.pair_motion import rigid,same


class TwoArm(TestCase):
    def setUp(self):
        self.skill = SimpleNamespace(w=SimpleNamespace(arms=dict(a="a",b="b")))
        self.tables = {"a":[1]*3,"b":[1]*3}
        self.inputs = []
        def inverse(arm,poses,base,branch):
            self.inputs.append((arm,poses,base,branch))
            return poses,np.resize(self.tables[arm],len(poses))
        self.engine = SimpleNamespace(FINER=(1,4),STEP=.006,REACH=.001,
            placed=lambda r,p:np.r_[p,r],kin=SimpleNamespace(inverse=inverse))
        self.skill.joined = lambda q:(q,None)
    def run_trial(self):
        return rigid(self.skill,self.engine,[[0,1],[2,3]],np.zeros(4),
                     np.array([.005,0.,0.,0.]),[1,-1],.7)
    def test_row_major_earliest_failure(self):
        self.tables.update(a=[1,1,0],b=[1,0,0])
        self.assertEqual(self.run_trial(),(None,("reach","b")))
        self.tables.update(a=[1,0,1])
        self.assertEqual(self.run_trial(),(None,("reach","a")))
    def test_both_endpoints_and_branches(self):
        q,why = self.run_trial()
        self.assertEqual(q.shape,(3,2,6))
        np.testing.assert_array_equal(q[:,1,0],[0.,.0025,.005])
        np.testing.assert_array_equal(q[-1,0],[.005,0,0,0,0,1])
        self.assertIsNone(why)
        self.assertEqual(self.inputs[1][2:],((.7,0.,0.),-1))
    def test_refine_until_first_valid(self):
        self.skill.joined = Mock(side_effect=[(None,("branch","jump")),(np.zeros((9,2,6)),None)])
        self.assertEqual(self.run_trial()[0].shape[0],9)
        self.assertEqual([len(e[1]) for e in self.inputs],[3,3,9,9])
    def test_shadow_is_bitwise_and_preserves_failures(self):
        self.assertFalse(same((np.array([0.]),None),(np.array([-0.]),None)))
        self.assertTrue(same((None,("reach","b")),(None,("reach","b"))))
        self.assertFalse(same((None,("reach","a")),(None,("reach","b"))))
