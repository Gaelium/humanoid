import unittest
import numpy as np

from robot import fold_path
from scripts import edge_place, gather_trials


class Placement(unittest.TestCase):
    def test_same_pick_and_timing(self):
        cases = list(edge_place.cases())
        control = list(gather_trials.edges())[13:15]
        self.assertEqual(cases[:2], control)
        self.assertEqual(len(cases), 8)
        t = np.arange(0., 3.801, .005)
        for i, c in enumerate(cases):
            original = control[i % 2]
            self.assertEqual(dict(c, exit_offset=-.012), original)
            np.testing.assert_array_equal(fold_path.request(c, t), fold_path.request(original, t))
            a = fold_path.times(c)["down"]
            end = fold_path.request(c, [a])[0]
            self.assertAlmostEqual(end[:, 0].mean(), (108 - 16 * (i // 2)) * .001)
            self.assertTrue(fold_path.check(c)["feasible"])
