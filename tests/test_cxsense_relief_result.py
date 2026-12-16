"""Independent checks on the public relief matrix and full-horizon claims."""
import json
from pathlib import Path
from unittest import TestCase

from cxsense import relief_study


class Result(TestCase):
    def test_all_prior_controls_and_interrupted_cases(self):
        path = Path(__file__).resolve().parents[1]/"cxsense"
        report = json.loads((path/"cxbrake03.json").read_bytes())
        prior = json.loads((path/"cxbrake02.json").read_bytes())
        self.assertEqual(report["prior"]["holds"],prior["rows_sha256"])
        records = report["records"]
        self.assertEqual(len(records),8)
        self.assertEqual(len(report["controls"]),6)
        self.assertEqual(sum(r["frames"] for r in records.values()),4129)
        results,advance = relief_study.score(records,report["controls"])
        self.assertEqual(results,report["comparisons"])
        self.assertEqual(advance,report["advance"])
        self.assertEqual([key for key,value in advance.items() if value],["Slow/Proximal"])
        for key,r in records.items():
            if "/S/" in key:
                self.assertIsNone(r["alarm_ms"])
                self.assertEqual((r["credited"],r["events"],r["checked_frames"]),(1,[],r["frames"]))
            else:
                self.assertEqual((r["credited"],r["delivery_ms"]),(0,45))
                self.assertIn("collision",r["events"])
                if key.endswith("Slow/Proximal"):
                    self.assertGreaterEqual(r["metrics"]["tip_mm"],30.)
                    self.assertGreater(r["loads"]["remaining"]["contact_ms"],17000)
                    self.assertLess(r["loads"]["first_s"]["impulse_Ns"],11.)
