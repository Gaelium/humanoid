"""No trajectories or hardware. Preserve the original G8 and G9 machine vetoes."""
from copy import deepcopy
import unittest

from cx import recovery_span as study


class RecoverySpan(unittest.TestCase):
    def test_expected_wheels_are_the_only_admitted_difference(self):
        rows = study.panels()
        groups = study.groups(rows)
        self.assertEqual(groups,[("nominal",.68)]*9+[("side_cup",.7308981)]*2+[("side_block",.5789617)]*2)
        for a,b in ((1,10),(9,2),(12,10)):
            wrong = deepcopy(rows)
            wrong[a]["machine_sha256"] = rows[b]["machine_sha256"]
            with self.assertRaises(RuntimeError):
                study.groups(wrong)
        for wrong in (rows[:12],rows[1:]+rows[:1],rows+[rows[-1]]):
            with self.assertRaises(RuntimeError):
                study.groups(wrong)

    def test_totals_do_not_borrow_from_the_other_hand(self):
        p = dict(opposed=3,loss=1,at_risk=2,outside=3,uncertain=1)
        h = dict(a={"64/64":p},b={"64/64":dict.fromkeys(p,0)})
        row = dict(group="nominal",case=["cup","still"],frames=4,hands=h)
        d = study.totals([row,row,dict(row,group="side_cup")])
        self.assertEqual(d["nominal/cup/a/64/64"]["opposed"],6)
        self.assertEqual(d["side_cup/cup/a/64/64"],p)
        self.assertEqual(d["side_cup/cup/b/64/64"]["loss"],0)
        with self.assertRaises(RuntimeError):
            study.totals([dict(row,frames=1)])
