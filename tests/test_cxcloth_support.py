"""Synthetic top and lower reaction directions for the passive Grip reader."""
import math
import unittest

import numpy as np

from cxcloth.support import GRIP, PERTURBATION, diagnose, projections, window


def one(applied, top=.05, lower=0., yaw=0.):
    raw = np.zeros((1, 2, 3, 3))
    raw[0, :, 0] = -np.asarray(applied, float)
    raw[0, :, 2, 0] = top
    raw[0, :, 2, 1] = lower
    return window(projections(raw, yaw, .78, 10699, 37454, PERTURBATION), slice(None))


class Support(unittest.TestCase):
    def test_equal_pressure_different_support(self):
        push = one([[0., 0., -.2]]*2, top=.2)
        lift = one([[0., 0., .2]]*2, top=.2)
        for case in (push, lift):
            self.assertEqual(case["bilateral"], 1)
            self.assertEqual(case["potential_weight"], 1)
            self.assertEqual(case["opposed_mN"]["all"], 0)
        self.assertEqual(push["downward_mN"]["bilateral"], 1)
        self.assertEqual(push["upper_weight"], 0)
        self.assertEqual(lift["upward_mN"]["bilateral"], 1)
        self.assertEqual(lift["lower_weight"], 1)
        self.assertLess(lift["up_mNs"][0], .1)
        self.assertGreater(lift["up_mNs"][1], .1)

    def test_squeeze_across_rotated_edge(self):
        for theta in (0., .13, math.pi/2., -math.pi/3.):
            x = np.array([math.cos(theta), math.sin(theta), 0.])
            squeeze = one([-.05*x, .05*x], yaw=theta)
            self.assertEqual(squeeze["opposed_mN"]["bilateral"], 1)
            self.assertLess(squeeze["peak_opposed_N"][0], .05)
            self.assertGreater(squeeze["peak_opposed_N"][1], .05)
            self.assertEqual(squeeze["potential_weight"], 0)
            self.assertLess(squeeze["into_mNs"][0], 0.)
            self.assertGreater(squeeze["into_mNs"][1], 0.)
            shove = one([.05*x, .05*x], yaw=theta)
            self.assertEqual(shove["opposed_mN"]["all"], 0)
            self.assertGreater(shove["into_mNs"][0], 0.)

    def test_lower_can_hide_top_direction(self):
        result = one([[0., 0., .04]]*2, lower=.05)
        self.assertEqual(result["lower"], 1)
        self.assertLess(result["peak_up_N"][0], 0.)
        self.assertGreater(result["peak_up_N"][1], 0.)
        self.assertEqual(result["upward_mN"]["all"], 0)
        lower_only = one([[0., 0., -.4]]*2, top=0., lower=.4)
        self.assertEqual(lower_only["downward_mN"]["all"], 0)
        self.assertEqual(lower_only["potential_weight"], 0)

    def test_empty_grip_and_physical_inconsistency(self):
        raw = np.zeros((6400, 2, 3, 3))
        ok = diagnose(raw, 0., .78, 4429, 37454, [0.]*24)
        self.assertTrue(ok["interpretable"])
        self.assertEqual(ok["initial"]["exchanges"], 4978)
        self.assertEqual(ok["late"]["exchanges"], 480)
        self.assertEqual(ok["grip"]["potential_weight"], 0)
        raw[17, 0, 0, 1] = 1.
        bad = diagnose(raw, 0., .78, 4429, 37454, [0.]*24)
        self.assertFalse(bad["interpretable"])
        self.assertEqual(bad["adverse_inconsistent"]["first_tick"], GRIP+17)
        self.assertNotIn("grip", bad)
        raw[17, 0, 2, 0] = -.1
        with self.assertRaises(ValueError):
            diagnose(raw, 0., .78, 4429, 37454, [0.]*24)

    def test_acquisition_grid_and_impulse_units(self):
        q = np.zeros((6400, 2, 3, 3))
        q[-480::20, :, 2, 0] = .05
        q[-480::20, :, 0, 2] = .05
        result = diagnose(q, 0., .78, 4429, 37454, [.05]*24)
        self.assertEqual(result["acquisition_hits"], 24)
        self.assertEqual(result["late"]["bilateral"], 24)
        self.assertEqual(result["initial"]["bilateral"], 0)
        self.assertEqual(result["grip"]["downward_mN"]["all"], 24)
        self.assertLess(result["late"]["up_mNs"][0], -.6)
        self.assertGreater(result["late"]["up_mNs"][1], -.6)
        with self.assertRaises(AssertionError):
            diagnose(q, 0., .78, 4429, 37454, [0.]*24)

    def test_unknown_lower_orientation_and_rounding(self):
        # Every generated vector lies inside its own exact Coulomb ball.
        theta = .37
        raw = np.zeros((100, 2, 3, 3))
        phi = np.arange(200).reshape(100, 2)*.17
        top = .06*np.stack((np.cos(phi), 0.*phi, np.sin(phi)), axis=-1)
        lower = .04*np.stack((np.sin(phi), np.cos(phi), 0.*phi), axis=-1)
        raw[:, :, 0] = -(top+lower)+1.e-7
        raw[:, :, 2, 0] = .05
        raw[:, :, 2, 1] = .035
        p = projections(raw, theta, .78, 4429, 37454, 0.)
        along = top[:, :, 0]*math.cos(theta)
        for bounds, actual in ((p.up, top[:, :, 2].sum(axis=1)), (p.into, along.sum(axis=1)),
                               (p.opposed, np.minimum(-along[:, 0], along[:, 1]))):
            self.assertTrue(np.all((bounds[:, 0] <= actual) & (actual <= bounds[:, 1])))
