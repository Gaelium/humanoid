"""Audit all public second-veto observations, including the failed slow approaches."""
import csv
import json
from pathlib import Path
from unittest import TestCase

from cxsense import pairs, stats
from cxsense import still_study as screen

FOLDER = Path(__file__).resolve().parents[1]/"cxsense"


class PublishedVeto(TestCase):
    def test_motion_and_optical_cost(self):
        data = json.loads((FOLDER/"cxview05.json").read_text())
        with (FOLDER/"cxview05.csv").open() as f:
            rows = list(csv.DictReader(f))
        with (FOLDER/"cxview04.csv").open() as f:
            prior = {(r["task"],r["cell"],r["profile"],r["method"]):r for r in csv.DictReader(f)}
        self.assertEqual(len(rows),1310)
        self.assertEqual(len({(r["task"],r["cell"],r["profile"]) for r in rows}),1310)
        self.assertEqual(set(data["profiles"]), set(pairs.VARIANTS)|set(screen.NEW))
        self.assertEqual((data["frames"],data["rays"],data["paired"]["frames"]),(2620,2620*512*384,240))
        for p,v in data["profiles"].items():
            selected = [r for r in rows if r["profile"]==p]
            def alarm(k):
                return {(r["task"],r["cell"]):r[k]==screen.MOTION for r in selected}
            self.assertEqual(v["motion"],stats.paired(alarm("decision"),alarm("reference")))
            self.assertEqual(v["unknown"],sum(r["decision"]==screen.UNKNOWN for r in selected))
            self.assertEqual(v["clear"],sum(r["decision"]==screen.CLEAR for r in selected))
            self.assertEqual(v["latency_ms"],stats.elapsed([int(r["ns"])/1.e6 for r in selected]))
            for r in selected:
                if r["decision"]!=r["reference"]:
                    self.assertEqual((r["reference"],r["decision"]),(screen.CLEAR,screen.MOTION))
                    self.assertIn(r["sign"],("-1","1"))
                    self.assertGreaterEqual(int(r["supported"]),2)
            if p in screen.NEW:
                continue
            for m in ("T","TV"):
                before, after = {}, {}
                accepted = 0
                for r in selected:
                    k = r["task"],r["cell"]
                    old = prior[k+(p,m)]
                    keep = r["decision"]==screen.CLEAR
                    before[k] = int(old["scene"])
                    after[k] = int(keep and before[k])
                    accepted += int(keep and int(old["accepted"]))
                self.assertEqual(v[m]["scene"],stats.paired(after,before))
                self.assertEqual((v[m]["accepted"],v[m]["wrong"]),(accepted,accepted-sum(after.values())))
        self.assertEqual(screen.decide(data["profiles"]),data["decision"])
        self.assertTrue(data["decision"]["advance"])
        self.assertEqual(data["profiles"]["creep"]["clear"],75)
        self.assertEqual(data["profiles"]["creep_back"]["clear"],0)
