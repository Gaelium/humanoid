"""Check Grip data linkage without importing CUDA or reading local journals."""
import csv
from hashlib import sha256
from io import StringIO
import json
import unittest

from cxcloth import panel


class JoinChecks(unittest.TestCase):
    def setUp(self):
        raw = (panel.ROOT/"cxcloth09_both2_grip.json").read_bytes()
        self.row = json.loads(raw)
        self.shape, self.force = (json.loads((panel.ROOT/f"cxcloth{i}_both2.json").read_bytes())
                                  for i in (11, 12))
        self.digest = sha256(raw).hexdigest()

    def check(self):
        return panel.checked(self.row, self.shape, self.force, self.digest, "both", 2)

    def test_rebuild(self):
        report = panel.build(2)
        self.assertEqual(report, (panel.ROOT/"cxcloth09_R2.csv").read_text())
        cases = {v["cell"]:v for v in csv.DictReader(StringIO(report))}
        self.assertEqual(list(cases), [n+"2" for n in panel.NAMES])
        self.assertEqual([n for n,r in cases.items() if r["acquisition_24"] == "24"], ["deep2","both2"])
        self.assertEqual([n for n,r in cases.items() if not r["monitor"]], ["both2"])
        self.assertEqual(self.check()["down_480"], 480)

    def test_mixed_trajectory_refused(self):
        self.force["chain_sha256"] = "0"*64
        with self.assertRaisesRegex(ValueError, "chain_sha256"):
            self.check()

    def test_mixed_design_refused(self):
        self.row["cell"]["inputs"]["aim_mm"] = 1.
        with self.assertRaisesRegex(ValueError, "design"):
            self.check()

    def test_incompatible_score_refused(self):
        self.shape["closure"]["acquired_fraction"] = 0.
        with self.assertRaisesRegex(ValueError, "observation"):
            self.check()

    def test_broken_or_incomplete_trajectory_refused(self):
        self.row["progress"]["fresh"] -= 2
        with self.assertRaisesRegex(ValueError, "trajectory"):
            self.check()
