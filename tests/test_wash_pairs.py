import unittest

from scripts.wash_report import pair


class CompareRelease(unittest.TestCase):
    def setUp(self):
        self.row=dict(id="a",solver="1",dt_us=250,case="Full M1",events="",verified=True,
                      x=.6,y=.0,z=.0,slider_mm_s=20,shaft_mm_s=18,slip_mm=9,
                      mean_left_N=10,mean_right_N=4,peak_seat_N=10,clear_ms=60)

    def compare(self,**updates):
        return pair(self.row,dict(self.row,id="b",**updates),"step")

    def test_signed(self):
        d=self.compare(x=-.6)
        self.assertEqual(d["signed_shift_mm"],1.2)
        self.assertTrue(d["both_pass"])
        self.assertEqual(d["issues"],"endpoint")
        self.assertFalse(self.compare(y=.8,z=.8)["agreement"])

    def test_tolerances(self):
        self.assertTrue(self.compare(x=-.4,slider_mm_s=22,mean_left_N=12,mean_right_N=5,clear_ms=65)["agreement"])
        self.assertEqual(self.compare(mean_left_N=12.1,mean_right_N=5.01,clear_ms=65.1)["issues"],"left right clear")
        self.assertEqual(self.compare(verified=False,x=None)["issues"],"unresolved")
        self.assertEqual(self.compare(clear_ms=None)["issues"],"clear")

    def test_task_and_agreement_are_distinct(self):
        self.row["events"]="slip speed"
        match=self.compare(events="speed slip")
        self.assertTrue(match["agreement"])
        self.assertFalse(match["both_pass"])
        self.assertEqual(self.compare(events="slip")["issues"],"gates")
