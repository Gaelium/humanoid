"""Audit the longer exposure interval against the stored short veto without a GPU."""
import csv
import json
from pathlib import Path
from unittest import TestCase

from cxsense import lag, span, stats, still_study as base

ROOT = Path(__file__).resolve().parents[1]/"cxsense"


class ExposureResults(TestCase):
    def test_alignment_and_policy(self):
        summary = json.loads((ROOT/"cxview06.json").read_bytes())
        with (ROOT/"cxview06.csv").open() as f:
            rows = list(csv.DictReader(f))
        with (ROOT/"cxview05.csv").open() as f:
            old = list(csv.DictReader(f))
        with (ROOT/"cxview04.csv").open() as f:
            outcomes = {(r["task"],r["cell"],r["profile"],r["method"]):int(r["scene"])
                        for r in csv.DictReader(f)}
        self.assertEqual((len(rows),summary["exposures"],summary["rays"],summary["paired"]["n"]),
                         (1310,3930,3930*512*384,262))
        self.assertLessEqual(summary["paired"]["max_m"],1.e-8)
        for a,b in zip(rows,old,strict=True):
            self.assertEqual(tuple(a[k] for k in ("task","cell","profile","short","r16","r2_16")),
                             tuple(b[k] for k in ("task","cell","profile","decision","right_digest16",
                                                  "preceding_digest16")))
            self.assertEqual(lag.combine(a["short"],a["long"]),a["both"])
            self.assertRegex(a["r4_16"],r"^[a-f0-9]{16}$")
        for p,v in summary["profiles"].items():
            group = [r for r in rows if r["profile"]==p]
            def motion(k):
                return {(r["task"],r["cell"]):r[k]==base.MOTION for r in group}
            for k in ("long","both"):
                self.assertEqual(stats.paired(motion(k),motion("short")),v["vs_short"][k])
            veto = [r for r in group if r["short"]==base.CLEAR and r["both"]!=base.CLEAR]
            self.assertEqual(len(veto),v["extra"])
            self.assertEqual(sum(r["both"]==base.CLEAR for r in group),v["clear"])
            self.assertEqual(sum(r["both"]==base.UNKNOWN for r in group),v["unknown"])
            self.assertEqual(stats.elapsed([int(r["ns"])/1.e6 for r in group]),v["latency_ms"])
            if p not in base.NEW:
                for k in ("T","TV"):
                    self.assertEqual(sum(outcomes[r["task"],r["cell"],p,k] for r in veto),
                                     v["lost_scenes"][k])
        self.assertEqual(span.decide(summary["profiles"]),summary["decision"])
