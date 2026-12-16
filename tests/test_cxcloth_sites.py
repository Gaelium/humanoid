"""Fixed contact sites and a separately clipped finite-barrel reference."""
import unittest

import numpy as np

from cxcloth.cuff import Contact, exact
from cxcloth.material_sites import Clipped, contact_sites, pressure
from robot.textile import Sheet, rectangle


class Sites(unittest.TestCase):
    def setUp(self):
        grid = rectangle((5, 4), (.016, .012))
        grid.vertices[:, 1] -= .006
        self.grid = grid

    def test_basis_and_virtual_work(self):
        # Interior perturbations produce triangles with three distinct x
        # values, exercising both subregions in the projected rule.
        x = self.grid.vertices.copy()
        x[np.isclose(x[:, 0], .004), 0] += x[np.isclose(x[:, 0], .004), 1]*.08
        sheet = Sheet(x, self.grid.triangles)
        rng = np.random.default_rng(7)
        velocity = rng.normal(size=x.shape)
        for name in ("nodes", "orbit12", "stagger12", "aligned24", "stagger48"):
            s = contact_sites(sheet, name, width=.009)
            expected = sheet.area*sheet.mass_fraction
            area = np.bincount(s.ids.ravel(), (s.bary*s.area[:, None]).ravel())
            np.testing.assert_allclose(area, expected, rtol=1.e-12)
            force = rng.normal(size=(len(s.ids), 3))
            nodal = s.scatter(force, len(x))
            self.assertAlmostEqual((s.points(velocity)*force).sum(), (nodal*velocity).sum())
            np.testing.assert_allclose(nodal.sum(axis=0), force.sum(axis=0), atol=1.e-12)
            np.testing.assert_allclose(np.cross(x, nodal).sum(axis=0),
                                       np.cross(s.points(x), force).sum(axis=0), atol=1.e-12)

    def test_joint_stack_and_stable_sites(self):
        v, tri = self.grid.vertices, self.grid.triangles
        stack = Sheet(np.vstack((v, v+[0., 0., .25])), np.vstack((tri, tri+len(v))))
        proposed = contact_sites(stack, "stagger12", first=len(v))
        lower = proposed.ids[:, 0] < len(v)
        old = contact_sites(self.grid, "nodes")
        np.testing.assert_array_equal(proposed.ids[lower], old.ids)
        np.testing.assert_allclose(proposed.area[lower], old.area)
        self.assertEqual((~lower).sum(), 12*len(tri))
        # Face permutation cannot rotate the phase of a material sample.
        a = contact_sites(self.grid, "stagger12")
        b = contact_sites(Sheet(v, tri[::-1]), "stagger12")

        def table(s):
            values = np.column_stack((s.points(v), s.area))
            return sorted(map(tuple, np.round(values, 13)))
        self.assertEqual(table(a), table(b))
        self.assertNotEqual(table(a), table(contact_sites(self.grid, "aligned12")))
        with self.assertRaises(ValueError):
            contact_sites(stack, first=1)

    def test_clipped_level_against_closed_form(self):
        points = 1000.*self.grid.vertices+[0., 0., 7.]
        ref = Clipped(self.grid, points)
        for x in (-4., -1., .3, 5.):
            expected = exact(Contact(x, 3.75, 4.), 12.)
            case = ref.integrate(np.array([x, 0., 10.75]), np.array([0., 1., 0.]), 2., 16, 16)
            self.assertAlmostEqual(case.load, expected.normal_sum, places=10)
            np.testing.assert_allclose(case.vector, [expected.tangent, 0., expected.up], atol=1.e-10)
            if case.load:
                self.assertAlmostEqual(case.center[0], expected.pressure_center, places=10)

    def test_finite_cap_and_reflection(self):
        point = np.array([[0., 33., 7.]])
        center = np.array([0., 0., 10.5])
        axis = np.array([0., 1., 0.])
        result = pressure(point, np.ones(1), center, axis, 2.)
        d = np.hypot(1.5, 1.)
        self.assertAlmostEqual(result.load, .05*(2.-d))
        np.testing.assert_allclose(result.vector/result.load, np.array([0., 1., -1.5])/d)
        other = pressure(point, np.ones(1), center, -axis, 2.)
        np.testing.assert_allclose(other.vector, result.vector)
        self.assertEqual(pressure(point+[0., 1., 0.], np.ones(1), center, axis, 2.).load, 0.)

    def test_clipping_with_tilt_and_shear(self):
        points = 1000.*self.grid.vertices+[0., 0., 7.]
        points[:, 0] += .15*points[:, 1]
        points[:, 2] += .02*points[:, 0]
        ref = Clipped(self.grid, points)
        v = np.array([0., 1., 0.])
        axis = np.array([.06, 1., -.002])
        axis /= np.linalg.norm(axis)
        # A fully loaded small interior patch avoids clipping singularities.
        small = rectangle((3, 4), (.001, .003))
        p = 1000.*small.vertices+[0., 0., 7.]
        p[:, 0] += .02*p[:, 1]
        p[:, 2] += .01*p[:, 0]
        center = np.array([.5, 1., 10.5])
        r = Clipped(small, p).integrate(center, axis, 2., 16, 12)
        rule = contact_sites(small, "stagger48")
        observed = pressure(rule.points(p), 1.e6*rule.area, center, axis, 2.)
        self.assertAlmostEqual(observed.load, r.load, delta=.0001)
        outside = ref.integrate(np.array([-15., 0., 10.8]), v, 2., 8, 8)
        self.assertEqual(outside.load, 0.)

    def test_registered_gate_counts_and_time_alignment(self):
        from cxcloth.material_sites import Pressure
        from cxcloth.site_replay import RULES, errors, overview, sample_ticks
        ticks = np.arange(37519, 71001)
        times = [{"threshold_mm": g, "at_s": t, "reached": True}
                 for g, t in ((8, 11.17775), (4, 11.31125), (0, 11.44450))]
        pairs = list(sample_ticks(ticks, .00025, times, times[-1]["at_s"]))
        self.assertEqual(len(pairs), 66)
        self.assertEqual(ticks[pairs[0][0]], 40800)
        self.assertEqual(ticks[pairs[-1][0]], 45778)
        detached = Pressure(0., np.zeros(3), np.zeros(3))
        live = Pressure(.005, np.array([0., 0., -.005]), np.array([1., 2., 7.]))
        rows = []
        for ref in (live, detached):
            for rule in RULES:
                result = detached if rule == "nodes" else ref
                rows.append(dict(rule=rule, dynamic_N=0., reference_N=ref.load, pad="inboard",
                                 ref_delta_N=0., ref_vector_N=0., ref_ok=True, sites_total=100,
                                 sites_top=10, **errors(result, ref)))
        summary = overview(rows)
        self.assertEqual(summary["also_zero_in_original_rule"], 1)
        self.assertFalse(summary["rules"]["nodes"]["cleared"])
        self.assertTrue(summary["rules"]["stagger12"]["cleared"])
        self.assertEqual(summary["rules"]["stagger12"]["gains_vs_nodes"], 1)
        rows[0]["ref_ok"] = False
        self.assertFalse(overview(rows)["rules"]["stagger12"]["cleared"])
