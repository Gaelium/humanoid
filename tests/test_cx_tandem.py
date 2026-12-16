"""Independent statics, sections and ledger checks for cxhand02."""
from decimal import Decimal
import unittest

import numpy as np

from hardware.cx_cost import hand_fit
from hardware.cx_cost import tandem as guide
from hardware.cx_cost import tandem_elastic as elastic
from hardware.cx_cost import tandem_web as web


class RigidSupport(unittest.TestCase):
    def test_package(self):
        c, h = guide.C56, guide.H50
        self.assertEqual(h.rows, (-60., -44., -10., 6.))
        self.assertEqual(c.rows, (-60., -50., -4., 6.))
        self.assertEqual(c.tail, h.tail)
        np.testing.assert_allclose(c.reserve, [5.05]*2)
        np.testing.assert_allclose(h.reserve, [2.55]*2)
        self.assertEqual(h.geometry()["guide_delta_g"], 90.)
        self.assertEqual(c.geometry()["guide_delta_g"], 50.)
        for code, pitch, length in (("MGN9H", 40, 150), ("MGN9H", 52, 150),
                                    ("MGN9H", 50, 160), ("MGN7C", 50, 150)):
            with self.assertRaises(ValueError):
                guide.Layout(code, pitch, length)

    def test_single_matches_independent_cross_products(self):
        for h, n in hand_fit.PROFILES:
            self.assertAlmostEqual(guide.single(h, n), hand_fit.load(h, n)["factor"], places=12)

    def test_roll_matters(self):
        c, h = guide.C56, guide.H50
        self.assertGreater(guide.pair(64, 48, c, .65, .65)["factor"], 3)
        self.assertLess(guide.pair(64, 48, c, .65, 1.)["factor"], 3)
        self.assertGreater(guide.pair(64, 48, h, .8, 1.)["factor"], 3)
        self.assertLess(guide.pair(64, 48, h, .9, 1.)["factor"], 3)

    def test_enclosure_against_direct_spring_equilibrium(self):
        h = guide.H50
        base, ux, uz, _ = guide.external(64, 48, h.front-h.pitch/2)
        limit = 1/guide.pair(64, 48, h)["factor"]
        y = np.array([-1., 1.])*h.pitch*.0005
        for split, rms in ((.2, (0., 20.45)), (.5, (0., 0.)), (.8, (20.45, 20.45))):
            for theta in (0., .73, 3.1, 5.2):
                loads = base+guide.TANGENT*(np.cos(theta)*ux+np.sin(theta)*uz)
                reaction = np.zeros((2, 5, len(loads)))
                reaction[0, 3] = loads[:, 3]
                for i, j, u, k in ((0, 4, -y, [split, 1-split]), (1, 2, y, [1-split, split])):
                    # Sum the forces and local moments of the four end springs.
                    cells = u[:, None] + np.outer(rms, [-.001, .001])
                    stiffness = np.repeat(k, 2)*.5
                    rows = np.column_stack((np.ones(4), cells.ravel()))
                    matrix = rows.T @ (stiffness[:, None]*rows)
                    motion = np.linalg.solve(matrix, loads[:, [i, j]].T)
                    force = (stiffness[:, None]*(rows @ motion)).reshape(2, 2, -1)
                    reaction[:, i] = force.sum(axis=1)
                    reaction[:, j] = ((cells-u[:, None])[:, :, None]*force).sum(axis=1)
                use = np.abs(reaction/h.block.scale[None, :, None]).sum(axis=1)
                self.assertLessEqual(use.max(), limit+1e-12)

    def test_rigid_height_bound(self):
        h = guide.H50
        allowance = guide.mismatch(h, .8, .05)
        self.assertAlmostEqual(allowance["use_per_N"]*allowance["step_um_Z0"]*2*86, .05)
        self.assertLess(allowance["step_um_Z1"], allowance["step_um_Z0"])
        self.assertEqual(guide.mismatch(h, .8, -.01)["K_delta_N"], 0.)
        with self.assertRaises(ValueError):
            guide.pair(64, 48, h, .49)
        with self.assertRaises(ValueError):
            guide.pair(64, 48, h, .7, 1.1)


class Bridge(unittest.TestCase):
    def test_signed_section(self):
        area, moment, _ = web.section("flat", False)
        self.assertAlmostEqual(area, 2.6*22.68)
        diag = area*np.square([2.6, 22.68])/12
        np.testing.assert_allclose(moment, np.diag(diag), atol=1e-10)
        removed = 2*(1.1*3.2 + 4.2 + .5*5.2)
        for shape in web.ANGLES:
            solid = web.section(shape, False)
            net = web.section(shape, True)
            self.assertAlmostEqual(solid[0]-net[0], removed)
            self.assertGreater(np.linalg.eigvalsh(net[1]).min(), 0.)
        self.assertAlmostEqual(web.torsion_rectangle(1., 1.), .140577, places=6)

    def test_force_and_moment_balance(self):
        for p in elastic.RADIAL:
            for f in (.2, .5, .8):
                a, b = elastic.response("rib", True, p, front=f)
                total = a+b
                length = guide.H50.pitch*.001
                total[2] -= length*a[1]
                total[4] += length*a[0]
                # The two independent roll bounds cannot act simultaneously.
                total[3] = a[3]
                np.testing.assert_allclose(total, np.eye(5, 6), atol=1.e-9)

    def test_rigid_motion_stores_no_beam_energy(self):
        k = elastic.stiffness(web.section("rib", True)[1], 69000.)
        zero = np.eye(4)
        front = zero.copy()
        front[:2, 2:] = guide.H50.pitch*np.eye(2)
        np.testing.assert_allclose(k @ np.vstack((zero, front)), 0., atol=1.e-6)

    def test_pin_limit_and_step_sensitivity(self):
        pinned = elastic.response("flat", False, "Z0", rms=0.)
        mapped = elastic.capacity(pinned)
        rigid = guide.pair(64, 48, guide.H50, .5, 1., 0.)
        self.assertAlmostEqual(mapped["factor_zero_step"], rigid["factor"], places=10)
        np.testing.assert_allclose(pinned[:, :, 5], 0., atol=1.e-9)
        for p in elastic.RADIAL:
            result = elastic.capacity(elastic.response("rib", True, p))
            for key in ("tripled_all_by_grade", "tripled_all_pair_plus_run", "tripled_external_only"):
                self.assertGreaterEqual(result[key]["C"], result[key]["H"])
                self.assertGreaterEqual(result[key]["H"], result[key]["P"])
            for grade in elastic.PAIR_UM:
                self.assertGreaterEqual(result["tripled_all_pair_plus_run"][grade],
                                        result["tripled_all_by_grade"][grade])
                self.assertGreaterEqual(result["tripled_all_by_grade"][grade],
                                        result["tripled_external_only"][grade]-1.e-12)

    def test_seat_and_cost_sensitivity(self):
        seat = web.seat()
        np.testing.assert_allclose(seat["nominal_penetration_mm"], [2.7, 2.3])
        self.assertAlmostEqual(seat["upper_ligament_mm"], .28)
        self.assertGreater(web.mass("rib", 64, 48)["hand_delta_g"], 90)
        cost = web.cost()
        self.assertEqual(sum(cost["changes_usd"].values()), Decimal("323.09"))
        self.assertEqual(cost["dry_cradle_usd"]["total"]-cost["delta_usd"], Decimal("6022.24"))
        self.assertIsNone(cost["qualified_delivered_usd"])


if __name__ == "__main__":
    unittest.main()
