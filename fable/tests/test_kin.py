import unittest

import mujoco as mj
import numpy as np

from fable import kin
from fable.g7 import requests
from fable.world import World, settings
from robot import home_domain as domain


def world():
    case = dict(requests({"cup"}, {"room"}, blocks=[0])[0], mode="M")
    return World(settings(case, domain.conditions(case)))


class Kinematics(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.w = world()

    def test_inverse_matches_compiled_model_on_both_elbow_branches(self):
        w = self.w
        rng = np.random.default_rng(5)
        checked = 0
        for _ in range(400):
            tag = "ab"[int(rng.integers(2))]
            arm = w.arms[tag]
            pose = np.array([rng.uniform(.2, .9), rng.uniform(-.5, .5), rng.uniform(.3, 1.3),
                             rng.uniform(-1.2, 1.2), rng.uniform(0., 1.5), rng.uniform(-.5, .5)])
            base = (rng.uniform(0., .4), 0., 0.)
            for branch in (1, -1):
                q, margin = kin.inverse(arm, pose, base, branch)
                if margin < 0.:
                    continue
                other = "b" if tag == "a" else "a"
                w.set(**{"q" + tag: q, "q" + other: w.stow[other]}, base=base)
                p, R = w.tcp(tag)
                self.assertLess(np.abs(p - pose[:3]).max(), 1e-9)
                self.assertLess(np.abs(R - kin.hand_axes(pose)).max(), 1e-9)
                self.assertLess(np.abs(kin.forward(arm, q, base)[:3] - pose[:3]).max(), 1e-9)
                checked += 1
        self.assertGreater(checked, 150)

    def test_branches_differ_only_in_elbow_side(self):
        arm = self.w.arms["a"]
        pose = np.array([.55, .1, .9, 0., np.pi / 2, 0.])
        q1, m1 = kin.inverse(arm, pose, (0., 0., 0.), 1)
        q2, m2 = kin.inverse(arm, pose, (0., 0., 0.), -1)
        self.assertGreater(min(m1, m2), 0.)
        self.assertAlmostEqual(q1[2], -q2[2])
        self.assertAlmostEqual(q1[0], q2[0])

    def test_stow_is_clear_and_housing_gap_is_positive(self):
        w = self.w
        w.set(w.stow["a"], w.stow["b"], (0., 0., 0.))
        room, own, grasp, _ = w.clearance()
        self.assertGreaterEqual(min(room, own), w.margin - 1e-9)
        self.assertGreater(w.housing(), .006)


if __name__ == "__main__":
    unittest.main()
