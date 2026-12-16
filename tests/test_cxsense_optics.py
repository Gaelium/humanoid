"""Unit fixtures use a fabricated stowed cup scene outside the scored panel."""
import inspect
from math import pi
import unittest

import numpy as np

from cxsense import optics, policy
from robot import depth, depth_pose, home_layout, home_view


def fixture():
    world = dict(home_layout.nominal("cup"), x=.504, y=.103, z=.846)
    case = dict(mode="A", camera_mount="right", task="cup", seed=611)
    _, model, data, _ = home_view.initial(case, world)
    return model, data


class CameraTests(unittest.TestCase):
    def test_rig(self):
        original = home_view.mount
        with optics.rig("single"):
            one, _ = fixture()
        with optics.rig("pair"):
            two, _ = fixture()
        self.assertIs(original, home_view.mount)
        self.assertAlmostEqual(2*one.geom("depth_unit").size[0], .1345)
        self.assertAlmostEqual(two.body_mass.sum() - one.body_mass.sum(), .232)
        self.assertGreater(two.geom("depth_unit_l").id, 0)
        self.assertAlmostEqual(2*fixture()[0].geom("depth_unit").size[0], .108)

    def test_frames_and_recasts(self):
        with optics.rig("pair"):
            model, data = fixture()
            before = model.geom_group.copy(), data.qpos.copy()
            frame = optics.observe(model, data, 611, "R", "nominal")
            expected = depth.Synthetic(home_view.calibration("right"), 611).read(model, data)
            np.testing.assert_array_equal(frame.image, expected)
            for profile in optics.PROFILES[1:]:
                with self.subTest(profile=profile):
                    stress = optics.observe(model, data, 611, "R", profile)
                    self.assertNotEqual(frame.digest, stress.digest)
                    self.assertEqual(stress.digest, optics.observe(model, data, 611, "R", profile).digest)
                    self.assertTrue(stress.image.any())
            np.testing.assert_array_equal(model.geom_group, before[0])
            np.testing.assert_array_equal(data.qpos, before[1])

    def test_no_hidden_inputs(self):
        self.assertEqual(tuple(inspect.signature(policy.estimate).parameters),
                         ("task", "frames", "baseline", "correction"))
        cam = home_view.calibration("right")
        image = np.zeros((cam.height, cam.width), np.uint16)
        frame = optics.Frame(cam, image)
        image.fill(834)
        self.assertFalse(frame.image.any())
        self.assertEqual(frame.__slots__, ("camera", "image"))
        with self.assertRaises(ValueError):
            frame.image.setflags(write=True)
        with self.assertRaises(depth_pose.Unseen):
            policy.estimate("cup", (frame,))

    def test_missing_is_unknown(self):
        cam = depth.Camera((0., 0., 0.), (0., 0., 1.), 16, 16, 10., up=(0., 1., 0.))
        image = np.full((16, 16), 1100, np.uint16)
        image[8, 8] = 0
        image[8, 9] = 480
        view = policy.View(cam, image, 1., np.eye(3))
        points = cam.rays.reshape(16, 16, 3)[8, [8, 9, 10]]
        np.testing.assert_array_equal(view.observed(points), [False, False, True])
        self.assertEqual(policy.clean(image)[8, 8], 0)
        self.assertEqual(policy.clean(image)[8, 9], 0)
        self.assertEqual(policy.clean(image)[0, 0], 1100)

    def test_registration(self):
        rng = np.random.default_rng(121)
        eye = np.array([0., -.2, 1.5])
        x = rng.uniform(.3, .9, 3000)
        y = rng.uniform(-.45, .45, 3000)
        points = np.c_[x, y, .005*x - .002*y - .009]
        k, axes, info = policy.level(points, eye)
        self.assertTrue(info["levelled"])
        np.testing.assert_allclose((eye+k*((points-eye)@axes.T))[:, 2], 0., atol=1.e-10)
        self.assertFalse(policy.level(points[:200], eye)[2]["levelled"])
        bad = points.copy()
        bad[:, 1] = 0.
        self.assertFalse(policy.level(bad, eye)[2]["levelled"])

    def test_handle_sign_is_optical(self):
        room = home_layout.nominal("mug")
        room.update(yaw=0., drive=.33, x=.49, y=.1, z=.72)
        votes = np.tile([.75, .1, .77], (15, 1))
        corrected, evidence = policy.handle(room, votes)
        self.assertEqual(evidence, [0, 15])
        self.assertAlmostEqual(corrected["yaw"], pi)
        self.assertEqual(room["yaw"], 0.)
        with self.assertRaises(depth_pose.Unseen):
            policy.handle(room, np.vstack([votes, votes+[.14, 0., 0.]]))

    def test_dual_probe_coverage(self):
        class Mask:
            def __init__(self, mask):
                self.mask = mask

            def observed(self, _):
                return self.mask

        mask = np.arange(25) < 12
        points = policy.probes(home_layout.nominal("cup"))
        self.assertEqual(policy.supported((Mask(mask),), points), (12, False))
        self.assertEqual(policy.supported((Mask(mask), Mask(~mask)), points), (25, True))
        blocked = np.ones(25, bool)
        blocked[[0, 1, 5, 6]] = False
        self.assertEqual(policy.supported((Mask(blocked),), points), (21, False))


if __name__ == "__main__":
    unittest.main()
