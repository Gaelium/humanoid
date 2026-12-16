"""Verify timing gates on portable public summaries. No imported Fable code."""
import json
from pathlib import Path
from unittest import TestCase

from cx import plan_bench, reach_follow
from cx.panel import PLAN

FOLDER = Path(__file__).resolve().parents[1]/"cx/results"


class FinalPlans(TestCase):
    def test_combined_decision(self):
        panel = json.loads((FOLDER/"cxplan01_full.json").read_text())
        pilot = json.loads((FOLDER/"cxplan01_diagnostic.json").read_text())
        pairs = panel["pairs"]
        self.assertEqual(panel["manifest"],pilot["manifest"])
        self.assertEqual(panel["completed"],28)
        self.assertEqual(pairs[:9],pilot["pairs"])
        self.assertEqual([p["seed"] for p in pairs], list(PLAN))
        self.assertEqual([p["V"]["planned"] for p in pairs], [True]*7+[False]*7)
        self.assertEqual([p["B"]["calls"] for p in pairs], [p["V"]["calls"] for p in pairs])
        self.assertEqual(sum(p["V"]["checks"] for p in pairs),142738)
        self.assertEqual(sum(p["B"]["checks"] for p in pairs),319134)
        self.assertTrue(panel["eligible"])
        for k,v in plan_bench.assess(pairs,False).items():
            self.assertEqual(v,panel[k])
        last = json.loads((FOLDER/"cxreach02.json").read_text())
        self.assertEqual(reach_follow.report(last["manifest"],last["rows"],last["starts"]),last)
        self.assertFalse(last["advance"])
        for p, r in zip(pairs[9:], last["rows"], strict=True):
            self.assertEqual(p["seed"],r["seed"])
            for tag in "BV":
                for k,v in r[tag].items():
                    self.assertEqual(v,p[tag][k])
            self.assertEqual(r["V"]["calls"], r["N"]["calls"])
            self.assertEqual(r["V"]["checks"], r["N"]["checks"])
