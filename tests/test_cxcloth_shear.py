"""Passive friction bound tests using synthetic data only."""
import unittest

import numpy as np

from cxcloth.shear import HALF_BIN, diagnose, envelope, moment


class Shear(unittest.TestCase):
    def test_multi_point_bound_and_quantization(self):
        rng = np.random.default_rng(120410)
        mu = .78
        n_batch, n_sites = 80, 70
        # Closely aligned and widely scattered normals. Include highly
        # loaded and weak contacts on other articles in the same readout.
        normal = rng.normal(size=(n_batch, n_sites, 3))
        normal[:40, :, 2] += 50.
        normal /= np.linalg.norm(normal, axis=-1, keepdims=True)
        tangent = np.cross(normal, [0., 1., 0.])
        tangent /= np.linalg.norm(tangent, axis=-1, keepdims=True)
        utilization = rng.random((n_batch, n_sites))
        utilization[:15] = 1.
        fn = rng.uniform(0., .001, (n_batch, n_sites))
        fn[:10, -3:] = 0.
        field = fn[..., None]*(normal+mu*utilization[..., None]*tangent)

        def read(x):
            return 2.*HALF_BIN*np.rint(x/(2.*HALF_BIN)).sum(axis=1)

        lo, hi = envelope(read(field), read(fn[:, :-3]), read(fn[:, -3:]), mu, n_sites-3, 3)
        truth = (fn[:, :-3]*utilization[:, :-3]).sum(axis=1)/fn[:, :-3].sum(axis=1)
        self.assertTrue(np.all(lo/hi <= truth))
        self.assertGreater((lo/hi)[:10].mean(), .98)
        self.assertLess((lo/hi)[40:].mean(), .05)

    def test_tight_endpoints_and_cancellation(self):
        mu = .78
        top = np.full(3, .06)
        force = np.array([[.06*mu, 0., .06], [0., 0., .06], [0., 0., 0.]])
        lo, hi = envelope(force, top, top*0., mu, 2, 0)
        np.testing.assert_allclose(lo/hi, [1., 0., 0.], atol=1.e-6)
        lo2, hi2 = envelope(force, top, top*0., mu, 2, 0, .001)
        self.assertLess(lo2[0]/hi2[0], lo[0]/hi[0])
        self.assertGreater(lo2[0]/hi2[0], .98)
        with self.assertRaises(ValueError):
            envelope(force, top, -top, mu, 2, 1)

    def test_axis_moment_change_of_reference(self):
        rng = np.random.default_rng(943)
        radius = .004
        packet = np.zeros((9, 6, 3))
        packet[:, 2, 1] = 1.
        dr = rng.uniform(-.03, .03, (9, 3))
        theta = np.linspace(-1., .7, 9)
        spoke = np.column_stack((np.sin(theta), np.zeros(9), -np.cos(theta)))
        points = dr+radius*spoke
        radial = -.03*spoke
        np.testing.assert_allclose(moment(radial, np.cross(points, radial), packet, dr), 0., atol=1.e-16)
        force = radial+.017*np.cross(spoke, [0., 1., 0.])
        np.testing.assert_allclose(moment(force, np.cross(points, force), packet, dr), -radius*.017)

    def test_two_pads_and_inconclusive_cases(self):
        n = 240
        packet = np.zeros((n, 2, 6, 3))
        packet[:, :, 1:4] = np.eye(3)
        radius, mu = .008, .78
        offset = np.tile([0., 0., -.021], (n, 2, 1))
        loads = np.zeros((n, 2, 3, 3))
        loads[:, 0, 2, 0] = .035
        loads[:, 0, 0] = [.035*mu, 0., .035]
        loads[:, 0, 1] = np.cross(offset[:, 0]-[0., 0., .010], loads[:, 0, 0])

        def score():
            return diagnose(loads, packet, offset, radius, mu, (5000, 40000), .00025)

        a, b = score()
        self.assertTrue(a["high_utilization"])
        self.assertAlmostEqual(a["signed_axial_ratio"], 1.)
        self.assertIsNone(b["high_utilization"])
        loads[:, 0, 2, 1] = .0002
        self.assertIsNone(score()[0]["high_utilization"])
        loads[:, 0, 2, 1] = 0.
        loads[0, 0, 0] *= 2.
        self.assertIsNone(score()[0]["high_utilization"])
        self.assertEqual(score()[0]["adverse"]["inconsistent_ticks"], 1)
