"""Fast synthetic checks for the independent cloth audit."""
import unittest

import numpy as np

from cxcloth.audit import drape_stats, wilson
from cxcloth.material import cylinder, samples, weights
from cxcloth.measure import discs, drape, hang_difference, shadow


class TextileChecks(unittest.TestCase):
    def test_isotropic_cylinder(self):
        for mapping in ("fx", "cx"):
            b = weights((3., 3.), mapping)
            for axis in np.linspace(0., np.pi, 13):
                self.assertAlmostEqual(cylinder(.002, 2., axis, b), 3., delta=1e-4)

    def test_anisotropy(self):
        for mapping in ("fx", "cx"):
            b = weights((4., 1.), mapping)
            self.assertAlmostEqual(cylinder(.001, 1., 0., b), b[0], delta=1e-5)
            self.assertAlmostEqual(cylinder(.001, 1., np.pi/2, b),
                                   (b[0] + 8*b[1])/9, delta=1e-5)
        for axis, target in [(0., 1.), (np.pi/2, 4.)]:
            self.assertAlmostEqual(cylinder(.001, 1., axis, weights((4., 1.), "cx")),
                                   target, delta=1e-5)
        for mapping, pair in [("cx", (1., 12.)), ("fx", (12., 1.))]:
            with self.assertRaises(ValueError):
                weights(pair, mapping)

    def test_overlapping_projections(self):
        # Two unit squares overlapping in a strip, plus a hidden copy.
        a = np.array([[0., 0.], [1., 0.], [1., 1.], [0., 1.]])
        t = np.array([[0, 1, 2], [0, 2, 3]])
        for offset in (0., .125, 1., 1.7):
            corners = np.vstack((a, a+[offset, 0.], a))
            tri = np.vstack((t, t+4, t+8))
            self.assertAlmostEqual(shadow(corners, tri, .005), 1+min(offset, 1.))
        self.assertEqual(shadow(a, [[0, 1, 0]]), 0.)
        with self.assertRaises(ValueError):
            shadow(a, t, 0.)

    def test_disc_and_cone(self):
        uv, t = discs(.005)
        self.assertEqual(len(uv), 3330)
        r = np.linalg.norm(uv, axis=1)
        self.assertAlmostEqual(drape(uv, t), 1., delta=.001)
        scale = np.minimum(1., .5 + .045/r)
        self.assertAlmostEqual(drape(uv * scale[:, None], t), .4375, delta=.002)

    def test_hang_is_euclidean_and_in_material_order(self):
        a = np.zeros((1271, 3))
        b = a.copy()
        b[::41] = [.003, .004, 0.]
        stats = hang_difference(a, b)
        self.assertAlmostEqual(stats["max_mm"], 5.)
        self.assertAlmostEqual(stats["rms_mm"], 5/np.sqrt(41))
        self.assertAlmostEqual(stats["rms_by_quarter_mm"][0], 5/np.sqrt(10))
        self.assertEqual(stats["rms_by_quarter_mm"][-1], 0.)
        self.assertEqual(stats["largest_rms_row_mm"], 0)
        with self.assertRaises(ValueError):
            hang_difference(a[1:], b)

    def test_tables_and_gates(self):
        rows = list(samples())
        self.assertEqual(len(rows), 9)
        self.assertAlmostEqual(rows[0].kes[0], 1.95e-6)
        self.assertAlmostEqual(rows[2].fast[0], 7.7e-6)
        self.assertAlmostEqual(rows[7].tensile[0], 6250.)
        self.assertTrue(drape_stats([0., .1, .2], [0., .1, .4])["passes"])
        self.assertFalse(drape_stats([0., .1, .2], [.2, .1, 0.])["passes"])
        self.assertAlmostEqual(wilson(0, 100)[1], .037, places=3)
        with self.assertRaises(ValueError):
            drape_stats([1., 2.], [1., np.nan])
