"""Independent signed-force reconstruction and nominal packing checks. No actuation."""
import unittest

import numpy as np

from hardware.cx_cost import guide_option as option


class GuideCandidate(unittest.TestCase):
    def test_original_checks_and_weak_axis(self):
        report = option.results()
        self.assertFalse(report["approved"])
        old = [x["baseline"]["factor"] for x in report["profiles"]]
        np.testing.assert_allclose(old,[2.40482144,2.50181174,2.64783009,2.64783009],rtol=1.e-8)
        self.assertTrue(all(row["matched"]["factor"] > 3. for row in report["profiles"]))
        self.assertTrue(all(row["low_tip"]["passes_projection"] == (row["nose"]==48)
                            for row in report["profiles"]))

    def test_independent_witness(self):
        g = option.OPTION
        for rounded in (False,True):
            for h,w in option.hand_fit.PROFILES:
                row = option.bound(g,h,w,play=3.5,rounded=rounded)
                side,q,a,x,y,z,s = row["vertex"]
                origin = np.array([113.4,q+g.center,-g.track])
                contact = .001*(np.array([x,q+y,z])-origin)
                mesh = .001*(np.array([99.65,11.1*side+a,-10.])-origin)
                def reaction(force):
                    rack = np.array([0.,-force[1],-force[1]*s*np.tan(np.deg2rad(20.))])
                    wrench = np.r_[(force+rack)[[0,2]],np.cross(contact,force)+np.cross(mesh,rack)]
                    return wrench/g.scale
                # Recover the force maximizing this supporting plane by direct moments.
                coeff = np.array([np.dot(reaction(v),row["sign"]) for v in np.eye(3)])
                if rounded:
                    force = np.hypot(36.,30.6)*coeff/np.linalg.norm(coeff)
                else:
                    coeff[1] = 0.
                    force = 30.6*coeff/np.linalg.norm(coeff)
                    force[1] = 36.
                self.assertAlmostEqual(np.abs(reaction(force)).sum(),row["use"],places=12)

    def test_mount_and_stroke(self):
        data = option.dimensions()
        self.assertEqual((data["end_closed_mm"],data["end_open_mm"]),(8.,3.))
        self.assertAlmostEqual(data["block_tab_mm"],.4)
        self.assertAlmostEqual(data["edge_at_head_mm"],.38)
        self.assertEqual(sorted(set(y for y,z in option.FASTEN)),[-20.,-7.,6.])
        self.assertEqual((option.MOUNTS[0][0],option.MOUNTS[-1][0]),(-32.5,67.5))
        self.assertAlmostEqual(data["guide_pair_g"],151.07)
        for q in range(55):
            center = q+option.OPTION.center
            self.assertTrue(-40. < center-25. < center+25. < 75.)
