import unittest

from scripts.withdraw_report import compare


class ReleaseAgreement(unittest.TestCase):
    def setUp(self):
        self.a=dict(case="Step",verified=True,events="",x=0.,y=0.,z=1.,id="a",solver="mu",
                    hand="Rigid 64",matched_case=157,dt_us=250.,slider_mm_s=20.,shaft_mm_s=12.,
                    slip_mm=.4,mean_left_N=2.,mean_right_N=3.,peak_seat_N=9.,clear_ms=60.,
                    sustained_ms=70.,later_peak_N=15.,later_impulse_Ns=.3,clearance_ms=240.)

    def test_separate_windows(self):
        b=dict(self.a,id="b",dt_us=125.,clear_ms=65.,sustained_ms=75.,later_peak_N=12.)
        self.assertTrue(compare(self.a,b)["agreement"])
        result=compare(self.a,dict(b,sustained_ms=76.,later_peak_N=11.99))
        self.assertTrue(result["original_agreement"])
        self.assertFalse(result["agreement"])
        self.assertEqual(result["issues"],"sustained return")
        self.assertAlmostEqual(result["delta_later_peak_N"],-3.01)
        self.assertEqual(result["delta_sustained_ms"],6.)

    def test_missing_window_and_small_return(self):
        a=dict(self.a,later_peak_N=1.)
        b=dict(a,sustained_ms=None,later_peak_N=2.,clearance_ms=None)
        z=compare(a,b)
        self.assertEqual(z["issues"],"sustained")
        self.assertIsNone(z["delta_gap_ms"])
        self.assertEqual(compare(a,dict(a,later_peak_N=2.1))["issues"],"return")
        with self.assertRaises(AssertionError):
            compare(a,dict(a,matched_case=158))
