import unittest
import numpy as np

from scripts import laydown_trials as trial
from robot import crease,crease_release as motion,fold_path


class Release(unittest.TestCase):
    def test_exact_reflection_conflicts_with_stationary_half(self):
        from scripts.crease_report import reflected

        m = reflected()
        self.assertAlmostEqual(m["stationary_mm"], 60.)
        self.assertAlmostEqual(m["far_edge_mm"], 120.)
        for k in ("fold_mm", "p90_mm", "reflected_mm", "hem_mm"):
            self.assertAlmostEqual(m[k], 0.)
        original = ["anchor"]
        self.assertEqual(crease.alternative(dict(m, pause_min_mm=6.), original), [])
        self.assertEqual(original, ["anchor"])
        self.assertEqual(crease.alternative(dict(m, pause_min_mm=6.),
                                           ["anchor", "slide"]), ["slide"])

    def test_control(self):
        rows=list(trial.cases())
        self.assertEqual(len(rows),16)
        for c in rows[:2]:
            np.testing.assert_array_equal(motion.path(c,.005),crease.path(c,.005))
        for c in rows:
            times=np.arange(0.,6.8001,.005)
            np.testing.assert_array_equal(motion.reference(c,times),crease.reference(c,times))
            self.assertEqual(motion.instants(c)[-1],1338)
            self.assertTrue({980,996,1118,1126}.issubset(motion.instants(c)))

    def test_one_sided_request_and_reach(self):
        for c in list(trial.cases())[::2]:
            end,low,follow=c["laydown"]
            r=motion.check(c)
            self.assertTrue(r["feasible"])
            q=motion.reference(c,np.arange(996,1119,dtype=float)*.01)
            self.assertEqual(q.shape,(123,4,5))
            self.assertAlmostEqual(q[0,:,0].mean(),end*.001)
            tip=fold_path.tips(c)[0]
            self.assertAlmostEqual(q[0,0,2]-tip.support[2],(low+3)*.001)
            self.assertAlmostEqual(q[-1,0,0]-q[0,0,0],(follow-1)*.0236)
            self.assertAlmostEqual(q[-1,1,0]-q[0,1,0],(follow+1)*.0236)
            if follow:
                np.testing.assert_allclose(q[:,0,0],q[0,0,0],rtol=0.,atol=1.e-12)
        self.assertRaises(ValueError,motion.reference,dict(c,laydown=[120,0,1]),np.array([9.8]))
