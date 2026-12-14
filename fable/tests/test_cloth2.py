"""Fast checks for the round-2 cloth package (class M, simulation only).

    python -m unittest fable.tests.test_cloth2                     # native: numpy + scipy tests
    "$GPU_PYTHON" -m unittest fable.tests.test_cloth2              # + solver on the Warp CPU device
    FABLE_CLOTH_GPU=1 "$GPU_PYTHON" -m unittest fable.tests.test_cloth2   # + one CUDA smoke test

The solver tests are skipped when Warp is not importable (native environment); the CUDA test is
skipped unless FABLE_CLOTH_GPU=1 and a CUDA device exists.  The first run in a fresh kernel cache
compiles the Warp module once (about a minute on a loaded machine); afterwards the whole file
takes well under a minute without a GPU.
"""
import json
import math
import os
import unittest

import numpy as np

from fable.cloth import drape, edgeref, elastica, fabricdata, foldpath, material, mesh as meshes

try:
    import warp  # noqa: F401
    HAVE_WARP = True
except Exception:  # pragma: no cover - native environment
    HAVE_WARP = False

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


class FoldPath(unittest.TestCase):
    def test_slack_path_never_pulls_the_flap_taut(self):
        for L, a, kind in ((.5, .04, "slack"), (.16, .02, "slack"), (.5, .08, "slack"), (.5, .015, "jhang"),
                           (.16, .01, "jhang")):
            hf = foldpath.HalfFold(L, band=.01, kind=kind, a=a)
            u, p, slack = hf.profile(400)
            self.assertGreater(slack.min(), -1e-5)                 # chord from the fold line <= flap length (+ layer offset)
            self.assertGreater(slack.max(), .05 * hf.r)            # and real slack in the middle
            x, z, psi = hf.pose(0.)
            self.assertAlmostEqual(x, L - .01, places=9)
            self.assertAlmostEqual(psi, 0., places=9)
            x, z, psi = hf.pose(1.)
            self.assertAlmostEqual(x, .01, places=6)               # mirror image about the fold line
            self.assertAlmostEqual(psi, math.pi, places=6)
            self.assertAlmostEqual(z, hf.z_top, places=6)
            self.assertTrue((p[:, 1] >= hf.z0 - 1e-12).all())      # never below the table height

    def test_round1_rigid_path_has_no_slack(self):
        hf = foldpath.HalfFold(.5, kind="rigid")
        _, _, slack = hf.profile(200)
        self.assertLess(slack.max(), 1e-9)
        self.assertLess(slack.min(), -3e-3)                        # the lift term stretches the flap

    def test_arc_length_parametrisation_and_rigid_band(self):
        hf = foldpath.HalfFold(.5, kind="slack")
        u = np.linspace(0., 1., 201)
        p = np.array([hf.pose(v)[:2] for v in u])
        seg = np.hypot(np.diff(p[:, 0]), np.diff(p[:, 1]))
        self.assertLess(seg.max() / seg.mean(), 1.02)              # constant speed along the path
        self.assertAlmostEqual(seg.sum(), hf.length, delta=1e-3)
        x0 = np.array([[.49, 0., 5e-4], [.495, .1, 5e-4], [.5, .3, 5e-4]])
        for v in (0., .3, .7, 1.):
            y = hf.band_positions(v, x0)
            self.assertTrue(np.allclose(np.linalg.norm(y[1:] - y[0], axis=1), np.linalg.norm(x0[1:] - x0[0], axis=1)))
        self.assertTrue(np.allclose(hf.band_positions(0., x0), x0))

    def test_edge_alignment_descriptor(self):
        m = meshes.make("hex0", .2, .1, .01)
        x = m.xyz()
        fold = m.uv[:, 0] > .1                                      # ideal half fold shifted by 3 mm
        x[fold, 0] = .2 - m.uv[fold, 0] + .003
        x[fold, 2] = .001
        d = foldpath.edge_alignment(x, m.uv, .2, .1)
        self.assertAlmostEqual(d["mean_mm"], 3., delta=1e-6)
        self.assertAlmostEqual(d["skew_mm"], 0., delta=1e-6)
        self.assertAlmostEqual(d["top_edge_height_mm"], 1., delta=1e-9)


class Drape(unittest.TestCase):
    def test_disc_mesh_and_flat_coefficient(self):
        m = drape.disc_mesh(.15, .01, .09)
        self.assertLess(abs(m.areas().sum() / (math.pi * .15 ** 2) - 1.), 2e-3)
        self.assertTrue((m.areas() > 0.).all())
        rad = np.hypot(m.uv[:, 0], m.uv[:, 1])
        self.assertGreater(int((np.abs(rad - .09) < 1e-9).sum()), 50)       # clamp ring on the disc edge
        x = np.concatenate((m.uv, np.zeros((m.n, 1))), 1)
        self.assertAlmostEqual(drape.drape_coefficient(x, m.tris, .09, .15), 1., delta=3e-3)

    def test_disc_mesh_has_no_oversized_triangles(self):
        # regression: the lattice once stopped short of the circle (caps meshed by long slivers)
        for h in (.01, .005, .0025):
            m = drape.disc_mesh(.15, h, .09)
            tc = m.uv[m.tris].mean(1)
            rad = np.linalg.norm(m.uv[m.tris] - tc[:, None], axis=2).max(1)
            self.assertLess(rad.max(), 2.2 * np.median(rad), h)
            self.assertLess(m.areas().max(), 2.5 * np.median(m.areas()), h)
            self.assertLess(abs(m.areas().sum() / (math.pi * .15 ** 2) - 1.), 2e-3)

    def test_coefficient_of_known_shapes(self):
        m = drape.disc_mesh(.15, .01, .09)
        rad = np.hypot(m.uv[:, 0], m.uv[:, 1])
        # everything outside the disc hangs straight down: shadow = disc
        x = np.concatenate((m.uv, np.zeros((m.n, 1))), 1)
        out = rad > .09
        x[out, :2] *= (.09 / rad[out])[:, None]
        x[out, 2] = -(rad[out] - .09)
        self.assertAlmostEqual(drape.drape_coefficient(x, m.tris, .09, .15), 0., delta=6e-3)
        # a cone of half the overhang radius: (0.12^2 - 0.09^2) / (0.15^2 - 0.09^2) = 0.4375
        x = np.concatenate((m.uv, np.zeros((m.n, 1))), 1)
        x[out, :2] *= ((.09 + .5 * (rad[out] - .09)) / rad[out])[:, None]
        self.assertAlmostEqual(drape.drape_coefficient(x, m.tris, .09, .15), .4375, delta=6e-3)

    def test_fold_count(self):
        m = drape.disc_mesh(.15, .01, .09)
        rad = np.hypot(m.uv[:, 0], m.uv[:, 1])
        ang = np.arctan2(m.uv[:, 1], m.uv[:, 0])
        for n in (4, 7):
            x = np.concatenate((m.uv, np.zeros((m.n, 1))), 1)
            f = np.clip((rad - .09) / .06, 0., 1.)
            x[:, :2] *= (1. - f * (.15 + .1 * np.cos(n * ang)))[:, None]
            self.assertEqual(drape.fold_count(x, m.uv, .15), n)

    def test_peirce_factor(self):
        self.assertAlmostEqual(drape.peirce_bending_length(1.), .5, delta=.01)
        # the exact heavy elastica read with the standard rule returns the input bending length
        c = .02
        lo, hi = 1.5 * c, 3. * c
        for _ in range(14):
            mid = .5 * (lo + hi)
            lo, hi = (mid, hi) if elastica.cantilever(mid, c, 250)["chord_deg"] < 41.5 else (lo, mid)
        self.assertAlmostEqual(.5 * lo / c, 1., delta=.01)


class PublishedData(unittest.TestCase):
    def test_table_is_complete_and_consistent(self):
        t = fabricdata.PETRAK_2021
        self.assertEqual(sorted(t), ["F%d" % i for i in range(1, 10)])
        dc = [t["F%d" % i].drape for i in range(1, 10)]
        self.assertEqual(dc, sorted(dc))                           # the source orders its fabrics by drape
        self.assertEqual((dc[0], dc[-1]), (.222, .647))
        f8 = t["F8"]
        self.assertAlmostEqual(f8.bending_length(0) * 1e3, 23.46, delta=.01)
        self.assertAlmostEqual(f8.bending_length(1) * 1e3, 16.06, delta=.01)
        self.assertAlmostEqual(f8.stiffness(0), 6250.)
        for m in t.values():
            self.assertTrue(.08 < m.rho < .4 and 0. < m.bend[1] <= m.bend[0] * 1.05 and 10. < m.shear < 100.)

    def test_default_fabric_against_the_published_range(self):
        d = fabricdata.default_fabric_check()
        lo, hi = d["c_range_mm"]
        self.assertTrue(lo < d["default"]["c_mm"] < hi)
        lo, hi = d["Y_range"]
        self.assertTrue(lo < d["default"]["Y"] < hi)
        self.assertGreater(d["shear_ratio_default_over_max"], 10.)  # isotropic shear modulus is far too stiff
        self.assertLess(d["default"]["rho"] * 1e3, d["terry_weight_range"][0] / 2.)   # lighter than any terry towel


class EdgeReference(unittest.TestCase):
    def setUp(self):
        f = material.COTTON
        self.f, self.C = f, f.Y / (1. - f.nu ** 2)

    def test_gradient_and_resting_height(self):
        m = edgeref.EdgeSheet(.05, .03, 2e-3, self.f.rho, self.f.B, self.C)
        rng = np.random.default_rng(0)
        q = m.x0.ravel() + 1e-4 * rng.standard_normal(m.x0.size)
        q[1::2] = np.abs(q[1::2]) + 2e-4
        e, g = m.energy(q)
        d = rng.standard_normal(q.size)
        d[np.repeat(m.held, 2)] = 0.
        fd = (m.energy(q + 1e-7 * d, False) - m.energy(q - 1e-7 * d, False)) / 2e-7
        self.assertLess(abs(fd - g @ d), 1e-5 * abs(fd))
        z = edgeref.resting_height(self.f.rho, 1e4, 5e-4)
        self.assertAlmostEqual(-1e4 * edgeref._bar1(np.array([z / 5e-4]))[0], self.f.rho * 9.81, delta=1e-9)
        self.assertTrue(4.5e-4 < z < 5e-4)

    def test_sdf_of_the_rounded_edge(self):
        d, gx, gz = edgeref.edge_sdf(np.array([-.05, .02, .001, 0.]), np.array([.001, -.03, .001, 0.]), .003)
        self.assertTrue(np.allclose(d[:2], [.001, .02]))
        self.assertAlmostEqual(d[2], math.hypot(.004, .004) - .003)
        self.assertAlmostEqual(d[3], math.hypot(.003, .003) - .003)
        self.assertTrue(np.allclose(gx ** 2 + gz ** 2, 1.))

    def test_drape_over_the_edge(self):
        m = edgeref.EdgeSheet(.08, .05, 2.5e-3, self.f.rho, self.f.B, self.C)
        p = m.solve()
        s = edgeref.summary(m, p)
        self.assertLess(s["residual"], 1e-6)
        self.assertGreater(s["min_gap_mm"], .3)
        self.assertLess(s["stretch"], 1e-3)
        # hangs lower than a cantilever clamped at the edge (the sheet lifts off behind the edge)
        clamped = elastica.cantilever(.05, self.f.bend_length)
        self.assertLess(s["tip_z_mm"], -clamped["drop"] * 1e3 - 3.)
        self.assertGreater(s["max_lift_mm"], .5)
        self.assertAlmostEqual(s["tip_x_mm"], 20.5, delta=1.)       # 1 mm / 0.5 mm reference runs: 20.51 / 20.39


class AuditRecheck(unittest.TestCase):
    def test_round1_audit_false_positives_on_a_flat_tilted_sheet_are_removed(self):
        from fable.cloth import audit, audit2
        m = meshes.make("hex0", .16, .04, .0025)
        c, s = math.cos(math.radians(21.4)), math.sin(math.radians(21.4))
        x = np.stack((.08 + (m.uv[:, 0] - .08) * c, m.uv[:, 1], 5e-4 + (m.uv[:, 0] - .08) * s), 1)
        raw, exact, sep = audit2.recheck(x, m.tris)
        self.assertEqual(raw, audit.intersections(x, m.tris))
        self.assertGreater(raw, 0)                     # round-off sign patterns on coplanar primitives
        self.assertEqual(exact, 0)
        self.assertGreater(sep, 2e-3)                  # the "crossing" primitives are 2.2 mm apart

    def test_a_real_crossing_survives_the_recheck(self):
        from fable.cloth import audit2
        x = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [.2, .2, -1], [.2, .2, 1], [5, 5, 5.]])
        tris = np.array([[0, 1, 2], [3, 4, 5]])
        raw, exact, sep = audit2.recheck(x, tris)
        self.assertEqual((raw, exact, sep), (2, 2, 0.))
        self.assertFalse(audit2.crosses_exact(x[3] + [2, 0, 0], x[4] + [2, 0, 0], x[0], x[1], x[2]))
        # segment at x = 2.2, y = 0.2 against the triangle: nearest point is the vertex (1, 0, 0)
        self.assertAlmostEqual(audit2.separation(x[3] + [2, 0, 0], x[4] + [2, 0, 0], x[0], x[1], x[2]),
                               math.hypot(1.2, .2), places=12)
        # touching (an endpoint in the triangle plane) is not a crossing
        self.assertFalse(audit2.crosses_exact([.2, .2, 0.], [.2, .2, 1.], x[0], x[1], x[2]))


class Evidence(unittest.TestCase):
    def test_summary_is_labelled_and_sanitised(self):
        path = os.path.join(ROOT, "fable", "evidence", "fxcloth02.json")
        if not os.path.exists(path):
            self.skipTest("summary not written yet")
        text = open(path).read()
        d = json.loads(text)
        self.assertEqual(d["evaluation_class"], "M")
        self.assertTrue(d["simulation_only"])
        self.assertFalse(d["fabric_measured_by_project"])
        for bad in ("/home/", "/Users/", "/tmp/", "@"):
            self.assertNotIn(bad, text)
        for g in d["gates"].values():
            self.assertIn(g["result"], ("pass", "fail", "open", "reported"))


@unittest.skipUnless(HAVE_WARP, "Warp is not importable in this environment")
class SolverCPU(unittest.TestCase):
    """The round-2 solver on the Warp CPU device, tiny problems."""

    @classmethod
    def setUpClass(cls):
        from fable.cloth import ipn
        from fable.cloth.bench import strip
        cls.ipn, cls.strip = ipn, staticmethod(strip)

    def test_gradient_matches_energy(self):
        ipn = self.ipn
        m, fixed, tip, L = self.strip("hex0", .03, .02, .005, .01, 0.)
        s = ipn.Solver([ipn.Part(m, m.xyz(), fixed=fixed)], material.COTTON, dt=1e-2, device="cpu")
        rng = np.random.default_rng(0)
        x = m.xyz() + 2e-4 * rng.standard_normal((m.n, 3))
        x[:, 2] -= .1 * np.maximum(x[:, 0], 0.) ** 2 / .03
        x[fixed] = m.xyz()[fixed]
        s.set_x(x)
        s.a_xn.assign(x)
        s.a_xt.assign(x)
        s._assemble()
        g = s.a_grad.numpy().copy()
        d = rng.standard_normal((m.n, 3))
        d[fixed] = 0.
        s.a_dx.assign(d)
        fd = (s._energy(1e-6) - s._energy(-1e-6)) / 2e-6
        self.assertLess(abs(fd - (g * d).sum()), 1e-4 * abs(fd))

    def test_static_cantilever_against_the_elastica(self):
        ipn = self.ipn
        m, fixed, tip, L = self.strip("hex0", .05, .02, .005, .01, 0.)
        s = ipn.Solver([ipn.Part(m, m.xyz(), fixed=fixed)], material.COTTON, dt=1e-2, device="cpu")
        s.settle()
        drop = float(-s.x()[tip, 2].mean())
        ref = elastica.cantilever(L, material.COTTON.bend_length)["drop"]
        self.assertLess(abs(drop / ref - 1.), .04)                 # formal run: -2.08 % at 5 mm
        self.assertLess(float(np.abs(s.strain()).max()), .005)

    def test_table_friction_holds_below_and_slides_at_the_coulomb_rate_above(self):
        ipn = self.ipn
        fab = material.COTTON
        out = {}
        for tan in (.36, .46):
            th = math.atan(tan)
            m = meshes.make("hex0", .03, .03, .01)
            s = ipn.Solver([ipn.Part(m, m.xyz(origin=(0., 0., 5e-4)))], fab, dt=4e-3, device="cpu",
                           gravity=(9.81 * math.sin(th), 0., -9.81 * math.cos(th)),
                           shapes=[ipn.Shape(ipn.PLANE, mu=.4)])
            s.step(50)
            out[tan] = (float(s.v()[:, 0].mean()), s.time, th)
        self.assertLess(out[.36][0], 1e-3)                          # creep below eps_v
        v, t, th = out[.46]
        self.assertAlmostEqual(v / t, 9.81 * math.cos(th) * (.46 - .4), delta=.03)   # 0.535 m/s2

    def test_sheet_rests_on_pinned_sheet_without_crossing(self):
        from fable.cloth import audit
        ipn = self.ipn
        base = meshes.make("hex90", .05, .05, .01)
        top = meshes.make("hex0", .03, .03, .01)
        parts = [ipn.Part(base, base.xyz(), fixed=np.arange(base.n)),
                 ipn.Part(top, top.xyz(origin=(.011, .012, .003)))]
        s = ipn.Solver(parts, material.COTTON, dt=4e-3, device="cpu", self_contact=True)
        s.step(40)
        z = s.x(1)[:, 2]
        self.assertTrue((z > 5e-4).all() and (z < 1.05e-3).all())   # inside the 1 mm barrier, above the base
        self.assertEqual(audit.intersections(s.x(), s.tris), 0)
        self.assertLess(float(np.abs(s.v()).max()), .02)


@unittest.skipUnless(HAVE_WARP and os.environ.get("FABLE_CLOTH_GPU") == "1", "set FABLE_CLOTH_GPU=1 (needs CUDA)")
class SolverGPU(unittest.TestCase):
    def test_release_lag_on_cuda(self):
        import warp as wp
        if not wp.is_cuda_available():
            self.skipTest("no CUDA device")
        from fable.cloth import bench2
        bench2.DEVICE = "cuda:0"
        r = bench2.release(2e-3, t_end=.12)[0]
        self.assertLess(abs(r["t90_s"] / .0751 - 1.), .05)          # round 1 (VBD): +140 %; formal run: +0.2 %
        self.assertEqual(r["stats"]["not_converged"], 0)


if __name__ == "__main__":
    unittest.main()
