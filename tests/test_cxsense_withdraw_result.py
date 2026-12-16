"""Recalculate both clearance decisions from the public trajectory summaries."""
import json
from pathlib import Path
from unittest import TestCase

from cxsense.withdraw_study import qualify


class WithdrawalResult(TestCase):
    def test_paired_clearance_and_unchanged_task_denominator(self):
        folder = Path(__file__).resolve().parents[1]/"cxsense"
        report,old = [json.loads((folder/f"cxbrake{i:02d}.json").read_bytes()) for i in (4,3)]
        self.assertEqual(report["prior"]["proximal"],old["rows_sha256"])
        rows = report["records"]
        self.assertEqual((len(rows),sum(v["frames"] for v in rows.values())),(8,4129))
        passed = {"LiftBack":True,"PathBack":True}
        for layout in ("plate/room","bin/both"):
            sentinel = rows[layout+"/S/PathBack"]
            self.assertEqual((sentinel["credited"],sentinel["events"],sentinel["alarm_ms"]),(1,[],None))
            self.assertEqual(sentinel["checked_frames"],sentinel["frames"])
            base = rows[layout+"/A/Stay"]
            self.assertEqual(base["loads"],old["records"][layout+"/A/Slow/Proximal"]["loads"])
            self.assertGreater(base["loads"]["remaining"]["contact_ms"],17000)
            self.assertFalse(base["clearance"]["clear"])
            for name in passed:
                r = rows[layout+"/A/"+name]
                gap = r["clearance"]
                self.assertEqual((r["credited"],r["delivery_ms"],gap["new_pairs"]),(0,45,0))
                self.assertEqual(gap["first_pairs"],base["clearance"]["first_pairs"])
                self.assertTrue(gap["valid"] and max(gap["initial_mm"])<=2.)
                self.assertEqual(gap["checked_samples"],r["samples"]-r["alarm_ms"]//5-200)
                self.assertEqual(gap["clear"],gap["last_after_ms"]<1000 and min(gap["minimum_mm"])>=2.)
                self.assertEqual(r["matched_stay_ticks"],r["alarm_ms"]//5+60)
                self.assertLessEqual(r["withdrawal"]["max_rate_fraction"],.236)
                self.assertEqual(r["decision"],qualify(base,r))
                passed[name] &= r["decision"]["passed"]
                if name=="PathBack":
                    self.assertLess(gap["last_after_ms"],r["delivery_ms"])
                    self.assertGreater(min(gap["minimum_mm"]),5.)
                    self.assertLessEqual(r["loads"]["remaining"]["contact_ms"],70)
                    self.assertEqual(r["loads"]["remaining"]["peak_N"],base["loads"]["remaining"]["peak_N"])
        self.assertEqual(report["advance"],passed)
        self.assertEqual(passed,{"LiftBack":False,"PathBack":True})
