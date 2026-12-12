import unittest
from robot.stop import ramp,solve


class Loss(unittest.TestCase):
    def test_profile(self):
        self.assertEqual(ramp(0),(0.,0.))
        self.assertEqual(ramp(.8),(1.,.4))
        self.assertAlmostEqual(ramp(1.6)[1],1.2)

    def test_brake_response(self):
        c = dict(design="belt",task="hardstop",brake=120,firm=True,
                 wrist=2.2,swing=True,load=.60,speed=.18,descent=.12)
        coast,secured = {},{}
        solve(dict(c,wheel=0),coast)
        solve(dict(c,wheel=2.2),secured)
        self.assertGreater(coast["metrics"]["travel_mm"],200)
        self.assertLess(secured["metrics"]["travel_mm"],35)
        self.assertIn("runout",coast["events"])
        self.assertEqual(secured["outcome"],"pass",secured)
