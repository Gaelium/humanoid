"""Tiny synthetic static checks, no archived trajectory or scored material."""
import unittest

import numpy as np

from cxcloth.equilibrium import AVAILABLE, probe, solve
from cxcloth.shell import Sheet, evaluate
from tests.test_cxcloth_shell import CLOTH, patch


@unittest.skipUnless(AVAILABLE, "Optional C++17 and Eigen 3 headers unavailable")
class EquilibriumChecks(unittest.TestCase):
    def test_exact_hessian_on_irregular_patch(self):
        regular = patch()
        uv = regular.uv.copy()
        uv[3] += [.001, -.002]
        uv[4] += [-.002, .001]
        rng = np.random.default_rng(12)
        xyz = np.column_stack((uv, np.zeros(len(uv)))) + rng.normal(0., .0006, (len(uv), 3))
        for held in (np.arange(6) < 3, np.zeros(6, dtype=bool)):
            s = Sheet.build(uv, regular.tri, held)
            perturbation = rng.normal(size=xyz.shape)
            perturbation[held] = 0.
            for rule in ("fx", "cx", "tensor"):
                k = s.stiffness(CLOTH.fast, rule)
                energy, gradient, product = probe(s, xyz, CLOTH, k, perturbation[~held], 13.)

                def state(y):
                    return evaluate(s, y, CLOTH, k, c12=13.)

                expected = state(xyz)
                self.assertAlmostEqual(energy, expected.energy, places=13)
                np.testing.assert_allclose(gradient, expected.gradient[~held], atol=1e-12)
                h = 1e-8*perturbation
                fd = (state(xyz+h).gradient-state(xyz-h).gradient)/2e-8
                np.testing.assert_allclose(product, fd[~held], atol=1e-6, rtol=1e-7)

    def test_hanging_vertex_torque(self):
        s = Sheet.build([[-.01, 0.], [.01, 0.], [0., .01], [0., -.01]],
                        [[2, 0, 1], [3, 1, 0]], np.array([True, True, True, False]))
        x = np.column_stack((s.uv, np.zeros(4)))
        k = s.stiffness(CLOTH.fast, "cx")
        r = solve(s, x, CLOTH, k, tolerance=1e-6)
        self.assertEqual(r.status, "stable")
        np.testing.assert_array_equal(r.xyz[s.held], x[s.held])
        self.assertLess(r.xyz[-1, 2], 0.)
        self.assertTrue(np.all(np.diff(r.trace[:, 0]) <= 1e-15))
        state = evaluate(s, r.xyz, CLOTH, k)
        self.assertLess(state.residual[-1], 1e-6)
        torque = k[0, 0]*state.angle[0]
        self.assertAlmostEqual(torque, -9.81*state.mass[-1]*r.xyz[-1, 1], delta=1e-13)
        self.assertEqual(solve(s, x, CLOTH, k, limit=0).status, "iteration_limit")

    def test_fixed_patch(self):
        base = patch()
        s = Sheet.build(base.uv, base.tri, np.arange(6) < 3)
        x = np.column_stack((s.uv, np.zeros(6)))
        for rule in ("cx", "tensor"):
            k = s.stiffness(CLOTH.fast, rule)
            r = solve(s, x, CLOTH, k)
            self.assertEqual(r.status, "stable")
            self.assertGreaterEqual(r.trace[:, 6].sum(), len(r.trace))
            state = evaluate(s, r.xyz, CLOTH, k)
            self.assertLess(state.residual[~s.held].max(), .005)
            self.assertAlmostEqual(r.trace[-1, 0], state.energy)
            np.testing.assert_array_equal(r.xyz[s.held], x[s.held])
        short = np.zeros((3, 3))
        with self.assertRaises(ValueError):
            solve(s, short, CLOTH, k)
        with self.assertRaises(ValueError):
            probe(s, x, CLOTH, k, short[:-1])
        self.assertEqual(solve(s, x*0., CLOTH, k).status, "invalid_state")
