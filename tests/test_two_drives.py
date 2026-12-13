import unittest
import numpy as np
from scripts.two_drives import cases,PICKS,DRIVES
from robot import fold_path,spread,stack
from robot.fingers import tips


class TwoHands(unittest.TestCase):
    def test_pressure_and_matching(self):
        rows=list(cases())
        self.assertEqual(len(rows),30)
        self.assertEqual({(c["matched_case"],c["opening"],c.get("series",{}).get("plant","direct"))
                         for c in rows},{(i,w,k) for i in PICKS for w in (.022,.036) for k in DRIVES})
        for c in rows:
            self.assertTrue(c["face_trace"] and c["check_gears"]=="three")
            self.assertEqual(c["face_mu"],.78)
            self.assertAlmostEqual(c["mass"],.116333333)
            self.assertEqual("series" in c,"reflected_kg" not in c)
            if c["model"]=="stack":
                motion=stack
            elif c["model"]=="spread":
                motion=spread
            else:
                motion=fold_path
            t=spread.PREP if motion==spread else 0.
            q=motion.request(c,np.array([t,t+1.8,t+11. if motion!=stack else 14.]))
            x=q[:,1::2,0]-q[:,::2,0]-sum(f.support[0] for f in tips(c))
            np.testing.assert_allclose(x,[[g,g] for g in [c["opening"],.0008,.048]],atol=1.e-8)

    def test_reference_and_geared_travel(self):
        for c in list(cases())[4::6]:
            if c["model"]=="stack":
                mask=fold_path.check_path(c,stack.trajectory(c,.005),.005)
            elif c["model"]=="spread":
                mask=spread.check(c)
            else:
                mask=fold_path.check(c)
            self.assertTrue(mask["feasible"])
            self.assertGreater(min(mask["joint_margin"]),0.)
            self.assertLess(mask["joint_margin"][4],.24)
