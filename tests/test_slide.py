import unittest
from robot import tilt_slide as test
from scripts.slide_cases import cases


class Slope(unittest.TestCase):
    def test_analytic(self):
        m=.111
        for angle in (0.,5.,10.):
            self.assertAlmostEqual(test.continuous(m,angle,0.),0.)
            u=test.continuous(m,angle,2.25)-test.continuous(m,angle,.25)
            self.assertAlmostEqual(u,-test.continuous(m,-angle,2.25)+test.continuous(m,-angle,.25))
            self.assertAlmostEqual((.1*18/m+.9*test.DECAY)*u,.2*test.load(m,angle)/m,places=10)
        self.assertRaises(ValueError,test.load,.111,20.)

    def test_motion(self):
        configs=list(cases())
        self.assertEqual(len(configs),24)
        for i in (4,18):
            row={}
            test.solve(configs[i],row)
            self.assertFalse(row["events"])
            self.assertEqual(row["metrics"]["hard_mm"],0.)
            self.assertEqual(len(row["metrics"]["samples"]),9)
            self.assertLess(row["metrics"]["peak_error_um"],.01)
