"""Synthetic slope, pressure, empty-band and load-conservation checks."""
import unittest

import numpy as np
from scipy.integrate import quad

from cxcloth.cuff import K, Contact, clipped, deviations, exact, forces, inward_target, outboard
from robot.textile import rectangle


class CuffChecks(unittest.TestCase):
    def test_tangent_basis(self):
        tilt = np.deg2rad(11.)
        x = outboard(3., 4., 3., .3, 11.)
        self.assertAlmostEqual(x.center*np.cos(tilt)-x.height*np.sin(tilt), -.5)
        self.assertAlmostEqual(x.center*np.sin(tilt)+x.height*np.cos(tilt), 4.7)
        self.assertAlmostEqual(inward_target(3., 6.), 7.5)
        with self.assertRaises(ValueError):
            inward_target(-1., 2.)
        with self.assertRaises(ValueError):
            outboard(2., 1., -1., .2, 0.)

    def test_exact_integrals(self):
        for section in (Contact(-.7, 3.8, 4.1), Contact(1., 3.8, 4.1), Contact(4., 9., 9.5)):
            lo, hi = section.support
            z, radius = section.height, section.effective_radius
            width = 33.
            a = exact(section, width)

            def force(s):
                return width*K*(radius-np.hypot(s-section.center, z))

            def unit(s):
                vector = np.array([s-section.center, -z])
                return vector / np.linalg.norm(vector)

            total = quad(force, lo, hi)[0]
            self.assertAlmostEqual(total, a.normal_sum)
            self.assertAlmostEqual(quad(lambda s: force(s)*s, lo, hi)[0]/total, a.pressure_center)
            for j, target in enumerate((a.tangent, a.up)):
                self.assertAlmostEqual(quad(lambda s: force(s)*unit(s)[j], lo, hi)[0], target)

    def test_distributed_work(self):
        # The middle column is offset to force non-axis-aligned side changes.
        sheet = rectangle((5, 7), (12., 24.))
        uv = sheet.vertices[:, :2].copy()
        uv[8:13, 0] += .7
        for section in (Contact(-.7, 3.8, 4.1), Contact(1., 3.8, 4.1), Contact(4., 9., 9.5)):
            stencil = clipped(uv, sheet.triangles, section)
            np.testing.assert_allclose(stencil.bary.sum(axis=1), 1.)
            self.assertGreaterEqual(stencil.bary.min(), -1e-14)
            self.assertGreater(stencil.area.min(), 0.)
            expected = exact(section, 24.)
            total, nodal = forces(uv, stencil, section)
            self.assertTrue(deviations(total, expected)["passed"])
            # Work of an affine nodal velocity must match the same quadrature.
            velocity = np.column_stack((.4-.1*uv[:, 1], 1.+.2*uv[:, 0]))
            p = np.einsum("nk,nki->ni", stencil.bary, uv[stencil.ids])
            delta = p[:, 0]-section.center
            d = np.hypot(delta, section.height)
            contact = K*stencil.area*(section.effective_radius-d)/d
            integral = np.sum(contact*((.4-.1*p[:, 1])*delta-(1.+.2*p[:, 0])*section.height))
            self.assertAlmostEqual(integral, np.sum(nodal[:, 1:]*velocity), places=11)

    def test_empty_and_truncated(self):
        sheet = rectangle((3, 4), (4., 5.))
        uv = sheet.vertices[:, :2]
        section = Contact(-5., 3., 4.)
        stencil = clipped(uv, sheet.triangles, section)
        self.assertEqual(len(stencil.ids), 0)
        total, nodal = forces(uv, stencil, section)
        self.assertTrue(deviations(total, exact(section, 5.))["passed"])
        self.assertFalse(nodal.any())
        with self.assertRaises(ValueError):
            clipped(uv, sheet.triangles, Contact(3., 2., 4.))
