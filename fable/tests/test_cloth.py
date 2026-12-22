"""Fast CPU checks for the cloth qualification package (numpy + scipy only, a few seconds).

    python -m unittest fable.tests.test_cloth

The GPU solvers are exercised by `fable.cloth.bench`; one optional smoke test runs here only when
FABLE_CLOTH_GPU=1 and Warp/Newton are importable (accelerated environment).
"""
import math
import os
import unittest

import numpy as np

from fable.cloth import audit, elastica, material, mesh as meshes


class Elastica(unittest.TestCase):
    def test_small_load_limit_and_published_value(self):
        r = elastica.cantilever(.005, .0237)
        self.assertAlmostEqual(r["drop"] / r["linear_drop"], 1., delta=2e-6 * 1e3)
        self.assertLess(abs(r["drop"] / r["linear_drop"] - 1.), 1e-5)
        # earlier independent review: L = 50 mm, c = 23.7 mm -> 34.14 mm (methods 0.17 % apart)
        r = elastica.cantilever(.05, .0237)
        self.assertLess(abs(r["drop"] * 1e3 - 34.14), .1)
        self.assertLess(abs(r["chord_deg"] - 45.2), .3)

    def test_reference_table_for_the_test_fabric(self):
        c = material.COTTON.bend_length
        for L, drop in ((.03, 8.838), (.05, 36.885), (.08, 72.461)):
            self.assertLess(abs(elastica.cantilever(L, c)["drop"] * 1e3 - drop), 2e-3)
        coarse, fine = (elastica.cantilever(.08, c, n)["drop"] for n in (250, 4000))
        self.assertLess(abs(coarse - fine), 1e-8)
        x, z = elastica.profile(.05, c)
        self.assertLess(abs(z[-1] - elastica.cantilever(.05, c)["drop"]), 1e-6)
        seg = np.hypot(np.diff(x), np.diff(z)).sum()
        self.assertLess(abs(seg - .05), 1e-6)       # inextensible

    def test_hinge_chain_needs_the_clamp_rule(self):
        c, L = material.COTTON.bend_length, .03
        ref = elastica.cantilever(L, c)["drop"]
        plain = [elastica.hinge_chain(L, c, h) / ref - 1. for h in (.005, .0025, .00125)]
        fixed = [elastica.hinge_chain(L, c, h, True) / ref - 1. for h in (.005, .0025, .00125)]
        self.assertGreater(plain[1], .10)                       # first order: +15 % at 2.5 mm
        self.assertLess(abs(plain[0] / plain[1] - 2.), .15)
        self.assertLess(fixed[1], .01)                          # second order: +0.65 %
        self.assertLess(abs(fixed[0] / fixed[1] - 4.), .4)


class Material(unittest.TestCase):
    def test_bending_length_and_lame(self):
        f = material.COTTON
        self.assertAlmostEqual(f.B, .2 * 9.81 * .022 ** 3, places=12)
        mu, lam = f.lame
        Y = 4. * mu * (mu + lam) / (2. * mu + lam)
        nu = lam / (2. * mu + lam)
        self.assertAlmostEqual(Y, f.Y, places=6)
        self.assertAlmostEqual(nu, f.nu, places=9)

    def test_neo_hookean_membrane_small_strain_limit(self):
        # energy density used by Newton's VBD membrane, finite differences about the rest state
        mu, lam = material.COTTON.lame
        ln = lam + mu
        alpha = 1. + mu / ln

        def psi(e1, e2, g=0.):
            F = np.array([[1. + e1, g], [0., 1. + e2]])
            return .5 * mu * ((F * F).sum() - 2.) + .5 * ln * (np.linalg.det(F) - alpha) ** 2
        d = 1e-4
        c11 = (psi(d, 0.) - 2. * psi(0., 0.) + psi(-d, 0.)) / d ** 2
        c12 = (psi(d, d) - psi(d, -d) - psi(-d, d) + psi(-d, -d)) / (4. * d ** 2)
        shear = (psi(0., 0., d) - 2. * psi(0., 0.) + psi(0., 0., -d)) / d ** 2
        self.assertLess(abs(c11 / (2. * mu + lam) - 1.), 1e-4)
        self.assertLess(abs(c12 / lam - 1.), 1e-4)
        self.assertLess(abs(shear / mu - 1.), 1e-4)
        # rest state is stress free
        self.assertLess(abs(psi(d, 0.) - psi(-d, 0.)) / (2. * d), 1e-3 * mu * d * 10.)


class Meshes(unittest.TestCase):
    def test_area_winding_manifold(self):
        for kind in ("grid", "forward", "diamond", "hex0", "hex45", "hex90"):
            m = meshes.make(kind, .06, .04, .005)
            a = m.areas()
            self.assertGreater(a.min(), 0., kind)
            self.assertLess(abs(a.sum() - m.lx * m.ly), 1e-12, kind)
            self.assertLess(abs(m.lumped_area().sum() - a.sum()), 1e-12, kind)
            e = meshes.edge_table(m.tris)
            # Euler characteristic of a disc
            self.assertEqual(m.n - len(e) + len(m.tris), 1, kind)
            self.assertGreater(m.quality(), .5, kind)

    def test_strip_has_a_straight_clamp_line(self):
        d = .0025 / math.sqrt(2.)
        for kind in ("grid", "diamondline", "hex0", "hex90", "hex45"):
            m = meshes.make(kind, .06, .02, .0025, lines=[0.], x0=-.01) if kind != "diamondline" else \
                meshes.diamond(16 * d, .02, .0025, x0=-4 * d, lines=[0.])
            on = np.abs(m.uv[:, 0]) < 1e-9
            self.assertGreaterEqual(on.sum(), 5, kind)
            e = meshes.edge_table(m.tris)
            # consecutive clamp-line vertices are joined by mesh edges
            ys = np.sort(m.uv[on, 1])
            line_edges = on[e[:, 2]] & on[e[:, 3]]
            self.assertEqual(int(line_edges.sum()), len(ys) - 1, kind)

    def _ratio(self, kind, deg, h=.004, kappa=5.):
        m = meshes.make(kind, .12, .12, h)
        e = meshes.edge_table(m.tris)
        rest = np.concatenate((m.uv, np.zeros((m.n, 1))), 1)
        uv = m.uv
        sel = e[:, 1] >= 0
        for k in range(4):
            v = np.where(e[:, k] >= 0, e[:, k], 0)
            sel &= (uv[v, 0] > .012) & (uv[v, 0] < .108) & (uv[v, 1] > .012) & (uv[v, 1] < .108)
        hh = meshes.hinge_height(rest, e)
        L = np.linalg.norm(rest[e[:, 3]] - rest[e[:, 2]], axis=1)
        th = meshes.dihedral(meshes.roll(m.uv, kappa, math.radians(deg)), e)
        energy = .5 * (1. / hh * L * th ** 2)[sel].sum()
        return energy / (.5 * kappa ** 2 * (hh * L / 3.)[sel].sum())

    def test_hinge_bending_direction_dependence(self):
        self.assertLess(abs(self._ratio("grid", 0.) - 1.), .03)
        self.assertLess(abs(self._ratio("grid", 45.) - 1.5), .05)       # diagonal fold 1.5x too stiff
        self.assertLess(abs(self._ratio("diamond", 0.) - 1.5), .05)
        for kind in ("hex0", "hex45"):
            for deg in (0., 30., 45., 90.):
                self.assertLess(abs(self._ratio(kind, deg) - 1.), .02, (kind, deg))

    def test_strain_measure(self):
        m = meshes.make("grid", .05, .03, .005)
        x = meshes.roll(m.uv, 30., .4)
        self.assertLess(np.abs(meshes.strain(x, m)).max(), 4e-3)        # chords of an isometric roll
        y = np.stack((1.02 * m.uv[:, 0], .99 * m.uv[:, 1], np.zeros(m.n)), 1)
        s = meshes.strain(y, m)
        self.assertLess(np.abs(s[:, 0] - .02).max(), 1e-9)
        self.assertLess(np.abs(s[:, 1] + .01).max(), 1e-9)


class Audit(unittest.TestCase):
    def setUp(self):
        self.m = meshes.make("grid", .06, .06, .0025)
        self.x = self.m.xyz()
        self.two = np.concatenate((self.m.tris, self.m.tris + self.m.n))

    def test_separated_layers_are_clean(self):
        x = np.concatenate((self.x, self.x + [.0007, .0004, .0008]))
        self.assertEqual(audit.intersections(x, self.two), 0)
        labels = np.repeat([0, 1], self.m.n)
        self.assertLess(abs(audit.min_gap(x, self.two, labels) - .0008), 1e-9)

    def test_crossing_sheets_and_single_poke_are_found(self):
        tilt = self.x.copy()
        tilt[:, 2] = (tilt[:, 0] - .03) * .2 + 1e-4 * tilt[:, 1]
        n, rows = audit.intersections(np.concatenate((self.x, tilt + [.0007, .0004, 0.])), self.two, pairs=True)
        self.assertGreater(n, 40)
        self.assertEqual(rows.shape[1], 3)
        x = np.concatenate((self.x, self.x + [.0007, .0004, .0008]))
        k = self.m.n + self.m.n // 2 + 5
        x[k, 2] = -.0004
        self.assertGreater(audit.intersections(x, self.two), 0)

    def test_tight_roll_does_not_false_alarm(self):
        m = meshes.make("grid", .2, .02, .0025)
        # Archimedean spiral with 1 mm layer spacing: many close layers, no crossing
        s = m.uv[:, 0]
        b = .001 / (2. * math.pi)
        r0 = .006
        th = (np.sqrt(r0 ** 2 + 2. * b * s) - r0) / b
        r = r0 + b * th
        x = np.stack((r * np.cos(th), m.uv[:, 1], r * np.sin(th)), 1)
        self.assertEqual(audit.intersections(x, m.tris), 0)
        self.assertEqual(audit.folded_hinges(x, m.tris), 0)

    def test_layer_order_probe(self):
        x = np.concatenate((self.x, self.x + [.0007, .0004, .0008]))
        label = np.repeat([0, 1], len(self.m.tris))
        gx, gy = np.meshgrid(np.linspace(.01, .05, 7), np.linspace(.01, .05, 7))
        probes = np.stack((gx.ravel() + 3e-4, gy.ravel() + 2e-4), 1)
        r = audit.layer_order(x, self.two, label, probes, [0, 1])
        self.assertEqual(r["ok"], r["probes"])
        k = self.m.n + self.m.n // 2 + 5
        x[k, 2] = -.0004
        r = audit.layer_order(x, self.two, label, np.array([x[k, :2] + [2e-4, 1e-4]]), [0, 1])
        self.assertEqual(r["wrong_order"], 1)
        self.assertEqual(r["first_bad"]["labels"], [1, 0])

    def test_point_triangle_distance_against_sampling(self):
        rng = np.random.default_rng(3)
        a, b, c, p = (rng.normal(size=(200, 3)) for _ in range(4))
        d = audit.point_triangle_distance(p, a, b, c)
        u = rng.random((4000, 1))
        v = rng.random((4000, 1)) * (1. - u)
        for k in range(0, 200, 23):
            pts = a[k] + u * (b[k] - a[k]) + v * (c[k] - a[k])
            brute = np.linalg.norm(pts - p[k], axis=1).min()
            self.assertLessEqual(d[k], brute + 1e-12)
            self.assertLess(brute - d[k], .08)


class Reference(unittest.TestCase):
    """Float64 static model of the discrete energy (membrane + hinges + weight)."""

    def test_gradient_matches_finite_differences(self):
        from fable.cloth import reference
        m = meshes.make("hex0", .03, .02, .005)
        fixed = np.nonzero(m.uv[:, 0] <= 1e-9)[0]
        model = reference.Model(m, material.COTTON, fixed)
        rng = np.random.default_rng(1)
        x = meshes.roll(m.uv, 20., .3) + rng.normal(scale=2e-4, size=(m.n, 3))
        _, g = model.energy(x)
        worst = 0.
        for i in np.nonzero(~model.fixed)[0][::5]:
            for k in range(3):
                xp, xm = x.copy(), x.copy()
                xp[i, k] += 1e-7
                xm[i, k] -= 1e-7
                worst = max(worst, abs((model.energy(xp)[0] - model.energy(xm)[0]) / 2e-7 - g[i, k]))
        self.assertLess(worst, 1e-6 * np.abs(g).max())
        flat = m.xyz()
        em, eb, _ = model.energy(flat, parts=True)
        self.assertAlmostEqual(em, 0., places=12)
        self.assertAlmostEqual(eb, 0., places=12)

    def test_sampler_reproduces_material_points(self):
        m = meshes.make("hex30", .1, .08, .005)
        ref = np.stack(np.meshgrid(np.linspace(0., .1, 11), np.linspace(0., .08, 9), indexing="ij"), -1).reshape(-1, 2)
        idx, w = meshes.sampler(m, ref)
        self.assertLess(np.abs((m.uv[idx] * w[..., None]).sum(1) - ref).max(), 1e-12)
        self.assertGreater(w.min(), -1e-9)


class Rates(unittest.TestCase):
    def test_courant_rule(self):
        from fable.cloth import bench
        f = material.COTTON
        self.assertEqual([bench.rate_for(h, f) for h in (.005, .0025, .00125)], [9600., 19200., 38400.])


@unittest.skipUnless(os.environ.get("FABLE_CLOTH_GPU") == "1", "set FABLE_CLOTH_GPU=1 in the accelerated environment")
class GpuSmoke(unittest.TestCase):
    def test_vbd_potential_gravity_cantilever(self):
        from fable.cloth import bench
        rows = bench.cantilever("vbd-pot", "hex0", .005, overhangs=(.05,), t_max=2.5)
        self.assertLess(abs(rows[0]["rel_err"]), .06)


if __name__ == "__main__":
    unittest.main()
