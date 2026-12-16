"""Frozen paired requests and trial identity for the public rooms."""
from collections import Counter
from dataclasses import asdict
import unittest

from cx import rooms, studies
from cxbench import homes
from robot import home_domain, home_layout


class PairedScenes(unittest.TestCase):
    def test_schedule(self):
        jobs,n = studies.jobs("cxrooms02")
        self.assertEqual((len(jobs),n,len({a.key for a in jobs})),(300,20,300))
        self.assertEqual(len(set(r.case["seed"] for r in jobs)),15)
        self.assertEqual(len(set(rooms.fixture(r.case)["scene_sha256"] for r in jobs)),60)
        self.assertEqual({(r.case["task"],r.case["cell"]) for r in jobs[:n]},
                         {("cup","same"),("drawer","room"),("sink","item"),("scrubber","both")})
        for cell in homes.CELLS:
            for tag in "ABCDJ":
                self.assertEqual(Counter(r.case["task"] for r in jobs if r.variant==tag and r.case["cell"]==cell),
                                 Counter(home_layout.FULL))
        self.assertEqual(Counter(r.variant for r in jobs[::5]),{k:12 for k in "ABCDJ"})
        self.assertEqual(asdict(jobs[0])["modes"],("E",))

    def test_condition_binding(self):
        jobs,_ = rooms.schedule()
        old = home_domain.conditions
        for j in jobs[::5]:
            with rooms.installed(j.case) as r:
                request = dict(j.case,mode="M")
                d = home_domain.conditions(request)
                self.assertEqual(r["scene"],d)
                d["drive"] = 0.
                self.assertEqual(r["scene_sha256"],homes.fingerprint(home_domain.conditions(request)))
                with self.assertRaises(ValueError):
                    home_domain.conditions(dict(request,seed=j.case["seed"]+1))
            self.assertIs(home_domain.conditions,old)
        with self.assertRaises(ValueError):
            rooms.fixture(dict(jobs[0].case,cohort="another"))

    def test_pair_costs_and_touch(self):
        rows = {(task,"both"):dict(credited=True,metrics=dict(interference=None)) for task in home_layout.FULL}
        test = dict(rows)
        test["cup","both"] = dict(credited=False)
        test["drawer","both"] = dict(credited=True,metrics=dict(interference=["tip","side"]))
        result = rooms.comparison(rows,test)
        self.assertEqual(result["paired"]["losses"],1)
        self.assertEqual(result["no_touch"]["losses"],2)
        self.assertEqual(result["families"],15)
        self.assertIsNotNone(result["family_mix95"])
        self.assertEqual(result,rooms.comparison(rows,test))
        test.pop(("cup","both"))
        with self.assertRaises(ValueError):
            rooms.comparison(rows,test)
