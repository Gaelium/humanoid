import unittest
from scripts.mesh_report import check,FIELDS


class Drift(unittest.TestCase):
    def setUp(self):
        self.p=dict(case=40,layers=2,passed=True,events="",strict_pass=True,numerical=False,id="a")
        self.p.update({k:5. for k,limit,label in FIELDS})

    def test_hold_limits(self):
        exact=dict(self.p,id="b",hold_min_mm=10.,force_N=6.,slider_mm_s=7.)
        self.assertTrue(check(self.p,exact,"test")["qualifies"])
        a=check(self.p,dict(exact,down_N=6.01,spring_N=3.99,lower_rise_mm=7.01),"test")
        self.assertEqual(a["issues"],"lower lift / vertical / spring")
        self.assertFalse(a["agreement"])
        self.assertFalse(a["qualifies"])

    def test_lost_patch_and_like_failures(self):
        empty=dict(self.p,id="b",slide_mm=None,events="slide lift",passed=False,strict_pass=False)
        changed=check(self.p,empty,"test")
        self.assertEqual(changed["issues"],"gates / drift")
        unchanged=check(empty,dict(empty,events="lift slide"),"test")
        self.assertTrue(unchanged["agreement"])
        self.assertTrue(unchanged["no_patch"])
        self.assertFalse(unchanged["qualifies"])
        self.assertFalse(check(self.p,dict(self.p,numerical=True),"test")["agreement"])
        self.assertFalse(check(self.p,dict(self.p,strict_pass=False),"test")["qualifies"])
