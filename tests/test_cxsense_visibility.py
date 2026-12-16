"""Synthetic endpoint and counterfactual noise checks. No recordings or accelerator."""
import unittest
from unittest.mock import patch

import numpy as np

from cxsense import optics, raygeometry, visibility
from robot import depth, home_layout


class AssignmentTests(unittest.TestCase):
    def test_order_and_unassigned_tail(self):
        draws = np.arange(8, dtype=float)
        mask = np.array([1, 0, 1, 1, 0, 0, 1, 0], bool)
        out = visibility.assigned(draws, mask)
        np.testing.assert_array_equal(out, [0, 4, 1, 2, 5, 6, 3, 7])
        np.testing.assert_array_equal(np.sort(out), draws)
        with self.assertRaises(ValueError):
            visibility.assigned(draws, mask.astype(int))

    def test_both_diagonals_are_the_exact_registered_images(self):
        camera = depth.Camera((0., 0., 0.), (1., 0., 0.), 32, 24, 28.)
        sensor = depth.Synthetic(camera, 31)
        old = np.linspace(.20, 3.9, len(sensor.cos))
        new = old.copy()
        new[8:15] = 1.
        new[120:330] = -1.
        for slot in visibility.SLOTS:
            frames, info = visibility.factorial(sensor, old, new, 31, slot)
            self.assertGreater(info["lost"], 0)
            self.assertGreater(info["added"], 0)
            self.assertGreater(info["reassigned"], 0)
            for key, distance in (("00", old), ("11", new)):
                actual = raygeometry.exposure(sensor, distance, 31, slot, "nominal")
                self.assertEqual(actual.digest, frames[key].digest)
            for g in ("0", "1"):
                np.testing.assert_array_equal(frames[g+"0"].image == 0, frames[g+"1"].image == 0)
            for e in ("0", "1"):
                shared = (frames["0"+e].image > 0) & (frames["1"+e].image > 0)
                np.testing.assert_array_equal(frames["0"+e].image[shared], frames["1"+e].image[shared])

    def test_mask_identity_precludes_noise_only_shift(self):
        sensor = depth.Synthetic(depth.Camera((0., 0., 0.), (1., 0., 0.), 16, 8, 10.), 99)
        old = np.ones(len(sensor.cos))
        frames, info = visibility.factorial(sensor, old, old+.03, 99, "R")
        self.assertEqual(info["reassigned"], 0)
        self.assertGreater(info["pixel_changes"]["00-11"], 0)
        self.assertEqual(frames["00"].digest, frames["01"].digest)
        self.assertEqual(frames["10"].digest, frames["11"].digest)
        with self.assertRaises(ValueError):
            visibility.factorial(sensor, old, old, 99, "L")


class EvidenceTests(unittest.TestCase):
    def test_independent_factorial_decomposition(self):
        totals = {"00": 4, "10": 7, "01": 6, "11": 8}
        self.assertEqual(visibility.effects(totals, 10),
                         dict(total_pp=40., geometry_pp=25., noise_pp=15., interaction_pp=-10.))
        symmetric = {"00": 6, "10": 7, "01": 5, "11": 6}
        data = visibility.effects(symmetric, 10)
        self.assertEqual(data["total_pp"], 0.)
        self.assertEqual(data["geometry_pp"], 10.)
        self.assertEqual(data["noise_pp"], -10.)

    def test_continuous_geometry_and_refusal_sensitivity(self):
        a = home_layout.nominal("mug")
        for key, value in (("x", .00026), ("z", -.00011), ("yaw", np.pi)):
            change = visibility.compare(a, dict(a, **{key: a[key]+value}))
            self.assertTrue(change["sensitivity"])
        self.assertFalse(visibility.compare(a, dict(a, x=a["x"]+.00024))["sensitivity"])
        self.assertTrue(visibility.compare(None, a)["sensitivity"])
        self.assertFalse(visibility.compare(None, None)["sensitivity"])
        delta = visibility.descriptions([visibility.compare(a, a), visibility.compare(a, None)])
        self.assertEqual((delta["both"], delta["trigger"]), (1, 1))

    def test_estimator_input_boundary_and_cpu_filter_restoration(self):
        original = visibility.policy.clean
        cam = depth.Camera((0., 0., 0.), (1., 0., 0.), 20, 12, 15.)
        image = optics.Frame(cam, np.full((12, 20), 1234, np.uint16))
        class Device:
            @staticmethod
            def clean(data):
                return original(data)
        calls = []
        def camera_only(task, data, method):
            self.assertEqual(task, "plate")
            self.assertEqual(tuple(data), ("R",))
            self.assertIs(data["R"], image)
            calls.append(method)
            if method == "R":
                visibility.policy.clean(image.image)
            return None, {"refusal": "fixture"}, 0.
        with patch.object(visibility.study, "choose", side_effect=camera_only):
            _, verified = visibility.infer("plate", image, Device())
        self.assertEqual(calls, ["S", "R"])
        self.assertIs(visibility.policy.clean, original)
        self.assertTrue(verified)


if __name__ == "__main__":
    unittest.main()
