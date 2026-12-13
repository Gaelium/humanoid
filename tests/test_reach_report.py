import unittest

from scripts.reach_report import row,groups,INPUTS,results


class MatchedReach(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.g=groups(INPUTS)

    def test_match_each_observation_once(self):
        data=results(self.g)
        self.assertEqual(len(set(x["original"] for x in data)),240)
        self.assertEqual(len(set(x["id"] for x in data)),240)
        for x in data:
            self.assertEqual(x["solver"],"4.1.0" if x["task"]=="Sink" else "3.3.7")
            self.assertAlmostEqual(x["slip_mm"]-x["prior_slip_mm"],x["delta_slip_mm"])
            if x["task"] in ("Load","Unload"):
                self.assertLessEqual(x["lower_mm"],x["upper_mm"])
                if x["upper_mm"]<2.:
                    self.assertIn("gap_margin",x["events"])

    def test_reject_mispaired_hand(self):
        a=self.g["reachsink"][0]
        control=self.g["wetlocal"][0]
        with self.assertRaises(AssertionError):
            row(a,self.g["loadedhand"][156])
        with self.assertRaises(AssertionError):
            row(a,self.g["wetlocal"][1])
        bad=dict(a,initial=dict(a["initial"],mu=.9))
        with self.assertRaises(AssertionError):
            row(bad,control)
        with self.assertRaises(AssertionError):
            row(dict(a,environment="3.3.7"),control)
