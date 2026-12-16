"""Validate the published plate prefixes and forced-input grids without private files."""
import json
from pathlib import Path
from unittest import TestCase

from cxsense import step_metrics
from cxsense.step_clock import Grid, GRIDS_NS, T0_MS


class GridReadback(TestCase):
    def test_clock_classification_and_impulse(self):
        study = json.loads((Path(__file__).resolve().parents[1]/"cxsense/cxstep01.json").read_text())
        rows = [r for group in study["rows"] for r in group["results"]]
        self.assertEqual(step_metrics.decide(rows), study["decision"])
        self.assertFalse(study["decision"]["consistent"])
        self.assertEqual(len({r["loss_sha256"] for r in rows if r["method"]=="feedback"}),1)
        for group in study["rows"]:
            trial = group["results"]
            self.assertEqual([r["ns"] for r in trial], list(GRIDS_NS)*2)
            self.assertEqual(trial[0]["method"], "feedback")
            self.assertTrue(trial[3]["reference_exact"])
            for key in ("grip","loads_sha256","final_sha256"):
                self.assertEqual(trial[0][key], trial[3][key])
            for r in trial:
                g = Grid(r["ns"])
                d = r["grip"]
                self.assertEqual((d["start_ms"],d["steps"]), (T0_MS,g.end-g.grip))
                self.assertEqual(len(d["phase_N"]), g.stride)
                self.assertEqual(d["peak_N"], max(d["phase_N"]))
                self.assertEqual(d["inherited_N"], d["phase_N"][0])
                self.assertEqual(d["phases_over"], sum(x>10. for x in d["phase_N"]))
                self.assertAlmostEqual(d["over_ms"], sum(d["phase_ticks_over"])*1000.*g.dt)
                self.assertEqual(d["peak_N"]>10., r["profile"]=="native")
                if r["method"] == "feedback":
                    self.assertAlmostEqual(r["acquired_ms"], 120.)
                    self.assertEqual((r["outer"],r["lost"],r["tape"]["frames"]), (3040,80,304))
                    self.assertEqual(r["events"], [])
                    self.assertEqual(r["prefix"]["steps"], g.end)
                    self.assertEqual(r["prefix"]["peak_N"], d["peak_N"])
                    self.assertEqual(d["inherited_N"]>10., r["profile"]=="native" and g.factor==1)
