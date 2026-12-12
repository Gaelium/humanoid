import unittest
import math
from robot import rack,stand
from scripts.jaw_audit import audit


class DriveMeasurements(unittest.TestCase):
    def test_velocity_limit(self):
        load,watts,f=rack.demands(-72.,-.040)
        self.assertAlmostEqual(load,-.72/.82)
        self.assertAlmostEqual(watts,4.*abs(load))
        self.assertGreater(f,1.)
        self.assertLess(abs(load),rack.RATED)
        self.assertEqual(rack.demands(72.,-.04)[-1],0.)
        self.assertAlmostEqual(rack.FREE,math.pi*.01/(3*.222))

    def test_average_two_slides(self):
        c=audit()[0]
        b,m,v,xml,_=stand.build(c)
        original={k:d for k,d in c.items() if k!="jaw_drive"}
        self.assertEqual(xml,stand.build(original)[3])
        a=rack.Audit(b,v,{})
        v.joint("al").qvel[0]=.060
        v.joint("ar").qvel[0]=-.060
        a.observe(0.)
        self.assertFalse(list(a.flags()))
        v.joint("ar").qvel[0]=.060
        a.observe(.001)
        self.assertEqual(list(a.flags()),["jaw_speed","jaw_free"])
        self.assertEqual(a.data["a"]["free_ms"],1.)
        self.assertAlmostEqual(a.data["a"]["path_mm"],.060)
