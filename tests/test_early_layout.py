import unittest
import numpy as np

from robot.pin_law import Pin
from hardware.cad import early_audit,early_layout as c


class EarlyLayout(unittest.TestCase):
    def test_nominal_tracks(self):
        self.assertEqual(len(early_audit.motion()),5)
        p=Pin("center")
        for theta in np.linspace(-c.STOP,c.STOP,1001):
            x=theta*c.PITCH
            self.assertAlmostEqual(abs(c.load(x)),p.load(.001*x),places=11)
            for ch in c.tracks():
                states=[c.pose(ch,theta,s) for s in (-1,1)]
                self.assertEqual(min(w["compression"] for w in states),0.)
                for a in states:
                    self.assertGreater(a["reserve"],0.)
                    self.assertGreaterEqual(a["free_gap"],0.)
                    self.assertLessEqual(a["free_gap"],c.GAP+1.e-10)
                    self.assertGreaterEqual(a["face"]-a["pin"]+1.e-10,c.PIN)
                    self.assertAlmostEqual(a["end"]-a["start"]+a["compression"],ch["free"])

    def test_rejection_and_seating(self):
        d=c.clearances()
        self.assertLess(d["tracks"][1]["coil_old"],0.)
        self.assertRaises(ValueError,c.load,2.75)
        self.assertAlmostEqual(d["body"]["rotation_overrun"],.0818635,places=6)
        self.assertGreater(c.load(2.303),36.)
        for k in c.tracks():
            nominal=c.pose(k,0.,1.)
            self.assertAlmostEqual(nominal["free_gap"],.0225)
            self.assertAlmostEqual(nominal["compression"],0.)

    def test_prediction(self):
        self.assertEqual(len(early_audit.check()["poses"]),9)
