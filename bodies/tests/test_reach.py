"""The numerical search beside the closed form of XLeRobot's arm."""
import json
import unittest

import numpy as np

import bodies
from bodies import model, reach
from fable import g7, kin, world
from robot import home_domain as domain


class Search(unittest.TestCase):
    def setUp(self):
        self.case = dict(g7.requests(blocks=(0,))[0], mode="M", **bodies.settings("xlerobot"))

    def test_it_finds_what_the_arm_can_do_and_nothing_else(self):
        rng = np.random.default_rng(4)
        with bodies.using("xlerobot"):
            w = world.World(world.settings(self.case, domain.conditions(self.case)))
            for tag in "ab":
                arm = w.arms[tag]
                q = arm.lower + np.r_[0., rng.uniform(.2, .8, 5)] * (arm.upper - arm.lower)
                pose = kin.forward(arm, q, (.2, 0., 0.))
                (mm, rad, _), made = reach.numeric(w, tag, pose, .2, .05, 25, rng, 0.)
                self.assertGreater(made, 0)
                self.assertLess(mm, reach.NEAR[0])
                self.assertLess(rad, reach.NEAR[1])
                far = pose + np.array([.6, 0., 0., 0., 0., 0.])
                (mm, _, _), made = reach.numeric(w, tag, far, .2, .05, 25, rng, 0.)
                self.assertEqual(made, 0)
                self.assertGreater(mm, 20.)

    def test_other_robots_compile_and_differ_in_one_thing(self):
        robots = reach.other_robots()
        for name, change in robots.items():
            with self.subTest(name=name), model.changed("xlerobot", change), bodies.using("xlerobot"):
                w = world.World(world.settings(self.case, domain.conditions(self.case)))
                arm = w.arms["a"]
                self.assertAlmostEqual(arm.height, model.number("xlerobot", "pan_z_m") + model.number("xlerobot", "rise_m"))
                self.assertEqual("upper_m" in change, "longer" in name)
        self.assertEqual(robots["as_it_is"], {})

    def test_saved_result(self):
        """data/xlerobot_reach.json: no refused pose may be one that the search found, or the closed form is wrong."""
        saved = json.loads((model.DATA / "xlerobot_reach.json").read_text())
        p = saved["poses"]
        self.assertGreaterEqual(p["poses"], 20)
        self.assertEqual((p["found_same_pitch"], p["control_found"]), (0, p["poses"]))
        self.assertEqual(len(saved["tasks"]), 15)
        self.assertIn("ratio to 1.80 N m, which is 1.83 times the rated 0.981 N m", saved["torque"])


if __name__ == "__main__":
    unittest.main()
