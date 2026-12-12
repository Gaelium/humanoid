import unittest

import mujoco as mj
import numpy as np

from robot.floor import STROKE, prepare
from robot.machine import inverse, BOUNDS, DESIGNS


class MachineTest(unittest.TestCase):
    def test_stroke(self):
        for design in DESIGNS:
            for strategy in ["one", "two", "drive"]:
                b, m, v, _, target = prepare(dict(design=design, tool="stick",
                                                 strategy=strategy, linked=True))
                self.assertEqual(m.joint("floating").type, mj.mjtJoint.mjJNT_FREE)
                self.assertEqual(m.neq, len(b.arms)*(1+int(bool(b.d.counter_kg))))
                self.assertTrue(np.all(m.eq_type == mj.mjtEq.mjEQ_JOINT))
                self.assertAlmostEqual(m.body_subtreemass[m.body("base").id], b.d.mass)
                self.assertTrue(np.all(m.actuator_forcelimited | m.actuator_ctrllimited))
                for t in np.linspace(0, STROKE.duration, 100):
                    poses, x, _, _ = target(t)
                    v.qpos[0] = x
                    for (side, tag), pose in zip(b.arms, poses):
                        q, distance = inverse(b.d, side, pose, x)
                        self.assertGreater(distance, 0)
                        self.assertTrue(np.all(np.abs(q) <= BOUNDS[:, 1]))
                        for axis, value in zip(("lift", "shoulder", "elbow", "yaw", "pitch", "roll"), q):
                            v.joint(tag + axis).qpos[0] = value
                    mj.mj_forward(m, v)
                    for (_, tag), pose in zip(b.arms, poses):
                        np.testing.assert_allclose(v.site(tag+"tcp").xpos, pose[:3], atol=1e-8)

    def test_at_rest(self):
        for t in STROKE.t:
            self.assertTrue(np.allclose(STROKE.at(t)[1], 0))
