"""Synthetic section mechanics, force conservation and deterministic restart."""
import unittest

import numpy as np

from cxcloth.material_sites import contact_sites, pressure
from cxcloth.strip_model import COMPILER, DT, Strip, restore, sparse
from robot.constitutive import energy
from robot.textile import Sheet, rectangle

CONFIG = dict(dt=DT, modulus=1800., bend=.00004, stiffness=5.e7, damping=.35,
              order=2, face_mu=.78, layer_mu=.35)


def poses(n, z=.02, start=.012, speed=0.):
    p = np.zeros((n, 2, 5, 3))
    p[:, :, 0, 2] = .02
    p[:, 0, 0, 0] = start+DT*speed*np.arange(n)
    p[:, 0, 0, 2] = z
    p[:, 0, 3, 0] = speed
    p[:, 1, 0, 0] = -.012
    p[:, :, 1, 1] = 1.
    p[:, :, 2, 2] = 1.
    return p


@unittest.skipUnless(COMPILER, "Require the C++17 strip solver")
class StripMechanics(unittest.TestCase):
    def setUp(self):
        sheet = rectangle((9, 6), (.032, .020))
        x = sheet.vertices.copy()
        x[:, 1] = (x[:, 1]-.010)*(1.-5.*x[:, 0])
        self.grid = Sheet(x, sheet.triangles)

    def strip(self, sub=30, rule="stagger12"):
        return Strip(self.grid, CONFIG, 2.*self.grid.area, rule, sub, .002)

    def test_static_energy_matches_full_triangles(self):
        strip = self.strip()
        s = strip.rest().sections
        x = s[:, 0].copy()
        s[:, 0] += .00002*np.cos(200.*x)
        s[:, 1] += .0004*np.sin(120.*x)
        surface = self.grid.vertices.copy()
        surface[:, 0] = s[strip.cell, 0]
        surface[:, 2] = s[strip.cell, 1]
        value, f = strip.energy(s)
        self.assertAlmostEqual(value, sum(energy(self.grid, surface, CONFIG)), delta=1.e-14)
        np.testing.assert_allclose(f.sum(axis=0), 0., atol=1.e-14)
        eps = 1.e-8
        for k in range(2):
            for j in range(len(s)):
                d = np.zeros_like(s)
                d[j, k] = eps
                fd = (strip.energy(s+d)[0]-strip.energy(s-d)[0])/(2.*eps)
                self.assertAlmostEqual(-fd, f[j, k], delta=2.e-9)

    def test_stationary_equilibrium(self):
        strip = self.strip()
        a = strip.rest()
        b = strip.advance(a, poses(40))
        np.testing.assert_allclose(b.state.sections, a.sections, atol=1.e-12)
        np.testing.assert_allclose(b.observations[:, :14], 0.)
        np.testing.assert_allclose(b.observations[:, 23], self.grid.area*2.*9.81, rtol=1.e-10)
        self.assertEqual(b.frames.shape, (2, 9, 5))

    def test_first_step_wrench_and_momentum(self):
        for rule in ("nodes", "stagger12"):
            strip = self.strip(1, rule)
            a = strip.rest()
            z = a.sections[0, 1]
            pose = poses(1, z+.00398)
            b = strip.advance(a, pose)
            r = b.observations[0]
            s = contact_sites(self.grid, rule)
            xyz = 1.e3*s.points(self.grid.vertices)+[0., 0., z*1.e3]
            q = pressure(xyz, 1.e6*s.area, 1.e3*pose[0, 0, 0], pose[0, 0, 1], 2.)
            self.assertAlmostEqual(r[0], q.load, places=12)
            self.assertGreater(r[0], 0.)
            np.testing.assert_allclose(r[1:3], q.vector[[0, 2]], atol=1.e-12)
            momentum = strip._arrays[0]@b.state.sections[:, 2:4]
            np.testing.assert_allclose(momentum/DT, r[1:3], atol=1.e-12)

    def test_shear_reacts_and_resumes(self):
        strip = self.strip()
        a = strip.rest()
        path = poses(80, a.sections[0, 1]+.003985, speed=-.015)
        whole = strip.advance(a, path)
        self.assertLess(whole.observations[:, 1].mean(), 0.)
        self.assertGreater(whole.observations[:, 3].mean(), 0.)
        self.assertGreater(whole.observations[:, 4].max(), 0.)
        self.assertFalse(a.history.any())
        first = strip.advance(a, path[:40])
        values = sparse(first.state, strip.m.sub)
        self.assertGreater(len(values["active"]), 0)
        self.assertLess(len(values["active"]), strip.m.count)
        second = strip.advance(restore(strip, values), path[40:])
        np.testing.assert_array_equal(whole.state.sections, second.state.sections)
        np.testing.assert_array_equal(whole.observations, np.vstack((first.observations, second.observations)))
        np.testing.assert_array_equal(whole.frames, np.vstack((first.frames, second.frames)))
        values["active"][0, 1] = strip.m.count
        with self.assertRaises(ValueError):
            restore(strip, values)

    def test_outside_model(self):
        strip = self.strip()
        a = strip.rest()
        with self.assertRaises(ArithmeticError):
            strip.advance(a, poses(1, .0089))
        a.sections[3, 0] = a.sections[2, 0]-.001
        with self.assertRaises(ArithmeticError):
            strip.advance(a, poses(1))
        with self.assertRaises(ValueError):
            strip.advance(strip.rest(), poses(3, speed=10.))
