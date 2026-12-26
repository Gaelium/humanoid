"""The numerical search beside the closed form of XLeRobot's arm."""
import json
import unittest

import mujoco as mj
import numpy as np

import bodies
from bodies import ceiling, model, reach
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


class Ceiling(unittest.TestCase):
    """The count without planner and arm solver, against the makers' file and the compiled model."""

    def test_its_chain_is_that_of_the_makers_file(self):
        f = lambda key: model.number("xlerobot", key)
        for row in json.loads((model.DATA / "xle_reference.json").read_text())["rows"]:
            pan, *q = row["ours"]
            ahead, shoulder = np.array([np.cos(pan), np.sin(pan), 0.]), np.array(row["shoulder"])
            r, z, tilt = ceiling.chain(np.array(q), f("roll_x_m"))
            got = np.array(row["roll"]) - shoulder
            np.testing.assert_allclose((r - f("step_m"), z), (got @ ahead, got[2]), atol=.0015)
            np.testing.assert_allclose((np.cos(tilt), -np.sin(tilt)), (np.array(row["axis"]) @ ahead, row["axis"][2]), atol=.002)

    def test_its_torque_is_that_of_the_compiled_model(self):
        rng = np.random.default_rng(2)
        for body in ceiling.BODIES.values():
            with self.subTest(body=body), bodies.using(body):
                case = dict(g7.requests(blocks=(0,))[0], mode="M", **bodies.settings(body))
                w = world.World(world.settings(case, domain.conditions(case)))
                parts, hand = ceiling.weights(w)
                self.assertAlmostEqual(hand, model.number("xlerobot", "hand_m"), places=3)
                for _ in range(20):
                    q = np.r_[0., rng.uniform(w.arms["a"].lower[1:5], w.arms["a"].upper[1:5]), 0.]
                    w.set(q, w.stow["b"], (0., 0., 0.))
                    w.v.qvel[:] = 0.
                    mj.mj_forward(w.m, w.v)
                    held = np.abs(w.v.qfrc_bias[[w.m.joint(f"apitch{k}").dofadr[0] for k in (1, 2, 3)]]).max()
                    self.assertAlmostEqual(float(ceiling.torque(q[2:5], hand, parts, 0.)), held, delta=.03)

    def test_it_finds_a_near_door_and_not_a_far_cup(self):
        near, far = ceiling.count(requests=(8, 15), draws=4_000_000)
        self.assertTrue(near["clear 1.8"])
        self.assertFalse(far["place"])
        doc = json.loads((model.DATA / "xlerobot_ceiling.json").read_text())
        for name in ("common/planner", "common/free", "light/planner", "light/free"):
            z = doc[name]
            self.assertEqual((z["asked"], len(z["rows"])), (150, 150))
            self.assertEqual([sum(r[1 + n] for r in z["rows"]) for n in range(len(z["counts"]))], list(z["counts"].values()))


if __name__ == "__main__":
    unittest.main()
