"""Independent verification of energy, gradients and curvature on synthetic sheets."""
import unittest

import numpy as np

from cxcloth.material import Fabric
from cxcloth.shell import Sheet, dihedral, evaluate

CLOTH = Fabric("synthetic", .2, (900., 1300.), 50., (8e-6, 5e-6), (3e-6, 7e-6), .3)


def patch(h=.01):
    y = np.sqrt(3)/2
    uv = h * np.array([[0, 0], [1, 0], [.5, y], [.5, -y], [1.5, y], [-.5, y]])
    return Sheet.build(uv, [[0, 1, 2], [3, 1, 0], [4, 2, 1], [5, 0, 2]])


class ShellChecks(unittest.TestCase):
    def test_guard(self):
        uv = np.array([[0., 0.], [0., 1.], [1., 0.]])
        for tri in [[[0, 2, 1], [0, 2, 1]], [[0, 1, 2]], [[0, 2, 2]], [[0, 2, -1]]]:
            with self.assertRaises(ValueError):
                Sheet.build(uv, tri)
        with self.assertRaises(ValueError):
            dihedral(np.zeros((1, 4, 3)))

    def test_one_element(self):
        uv = np.array([[0., 0.], [.03, 0.], [0., .01]])
        s = Sheet.build(uv, [[0, 1, 2]])
        a = .5*.01*.03
        f = np.array([[1.04, .2], [0., 1.01], [0., 0.]])
        state = evaluate(s, uv@f.T, CLOTH, s.stiffness(CLOTH.fast, "fx"))
        eu, ev = (1.04**2-1)/2, (1.01**2+.2**2-1)/2
        self.assertAlmostEqual(state.stretch_J[0], .5*a*(900*eu**2+1300*ev**2))
        self.assertAlmostEqual(state.shear_J[0], .5*a*50*(1.04*.2)**2)
        self.assertAlmostEqual(state.mass.sum(), a*.2)
        np.testing.assert_allclose(state.strain[0], np.linalg.svd(f, compute_uv=False)[::-1]-1.)
        np.testing.assert_allclose(state.gradient.sum(0), [0., 0., .2*a*9.81], atol=1e-13)

    def test_bend_only_rotation(self):
        s = Sheet.build([[0., 0.], [.1, 0.], [0., .1], [0., -.2]],
                        [[2, 0, 1], [3, 1, 0]], np.array([True, True, True, False]))
        turn = .37
        xyz = np.column_stack([s.uv, np.zeros(4)])
        xyz[-1, 1:] = [-.2*np.cos(turn), .2*np.sin(turn)]
        k = s.stiffness(CLOTH.fast, "cx")
        state = evaluate(s, xyz, CLOTH, k, (0., 0., 0.))
        self.assertAlmostEqual(state.angle[0], -turn)
        self.assertAlmostEqual(k[0, 0], 2*CLOTH.fast[1]*.1/.15)
        self.assertAlmostEqual(state.energy, .5*k[0, 0]*turn**2)
        self.assertTrue(s.line[0])
        np.testing.assert_allclose(s.curvature() @ state.angle,
                                   [0., 0., 0., 0., turn/.1, 0.], atol=1e-13)
        np.testing.assert_allclose(state.gradient.sum(0), 0., atol=1e-14)
        np.testing.assert_allclose(np.cross(xyz, state.gradient).sum(0), 0., atol=1e-14)

    def test_arbitrary_quadratic_curvature(self):
        s = patch(1e-5)
        for target in ([1., 0., 0.], [1., 2., -.3], [0., 0., 4.], [1., -1., 0.]):
            a, b, c = target
            u, v = s.uv.T
            theta, _ = dihedral(np.column_stack([u, v, (a*u*u+b*v*v+2*c*u*v)/2])[s.hinge])
            np.testing.assert_allclose((s.curvature() @ theta)[:3], target, atol=1e-8)

    def test_static_gradient(self):
        s = patch()
        rng = np.random.default_rng(27)
        xyz = np.column_stack([s.uv, np.zeros(6)]) + rng.normal(0., 7e-4, (6, 3))
        for rule in ["fx", "cx", "tensor"]:
            k = s.stiffness(CLOTH.fast, rule)
            state = evaluate(s, xyz, CLOTH, k, c12=20.)
            for j in range(xyz.size):
                h = np.zeros_like(xyz)
                h.flat[j] = 1e-8
                energy_a = evaluate(s, xyz+h, CLOTH, k, c12=20.).energy
                energy_b = evaluate(s, xyz-h, CLOTH, k, c12=20.).energy
                self.assertAlmostEqual((energy_a - energy_b)/2e-8, state.gradient.flat[j], delta=1e-8)

    def test_rigid_invariance(self):
        s = patch()
        xyz = np.column_stack([s.uv, np.zeros(6)])
        k = s.stiffness(CLOTH.fast, "tensor")
        np.testing.assert_allclose(evaluate(s, xyz, CLOTH, k).residual, 9.81)
        xyz[[3, 5], 2] = [.002, -.001]
        q = np.array([[0., -1., 0.], [0., 0., -1.], [1., 0., 0.]])
        left = evaluate(s, xyz, CLOTH, k, np.zeros(3))
        right = evaluate(s, xyz @ q + 2, CLOTH, k, np.zeros(3))
        np.testing.assert_allclose(left.gradient @ q, right.gradient, atol=1e-12)
        self.assertAlmostEqual(left.energy, right.energy)


class BalanceChecks(unittest.TestCase):
    def test_point_gradient(self):
        from cxcloth.balance import directional_check
        s = patch()
        xyz = np.column_stack([s.uv, np.zeros(6)])
        xyz[2, 2] = .0003
        k = s.stiffness(CLOTH.fast, "fx")
        state = evaluate(s, xyz, CLOTH, k)
        self.assertLess(directional_check(s, xyz, CLOTH, k, state,
                                          np.argmax(state.residual)), .001)

    def test_swing_and_reflection_are_independent(self):
        from cxcloth.balance import hang_modes
        x, z = np.meshgrid(np.linspace(0, .3, 31), np.linspace(0, -.4, 41), indexing="ij")
        y = .2*z*x
        a = np.stack((x, y, z), axis=-1)
        b = np.stack((x, -z, y), axis=-1)
        turn = hang_modes(a.reshape(-1, 3), b.reshape(-1, 3))
        self.assertAlmostEqual(turn["swing_deg"], -90.)
        self.assertAlmostEqual(turn["swing_rms_mm"], 0.)
        self.assertFalse(turn["halves_with_reflection"])
        b = np.stack((x, y[::-1], z), axis=-1)
        flip = hang_modes(a.reshape(-1, 3), b.reshape(-1, 3))
        self.assertAlmostEqual(flip["reflected_rms_mm"], 0.)
        self.assertFalse(flip["halves_with_swing"])
