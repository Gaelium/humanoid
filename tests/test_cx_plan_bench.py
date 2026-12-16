"""Portable tests for the planning-only comparison, including disqualification."""
from types import SimpleNamespace
import unittest

from cx.panel import PLAN
from cx.plan_bench import assess, audit_plan, ratio


def planning_rows():
    return [dict(task=str(i%7), historical="complete" if i < 7 else "path",
                 B=dict(cpu=2., wall=4.), V=dict(cpu=1., wall=5.), changed=[])
            for i in range(14)]


class PairedPlans(unittest.TestCase):
    def test_clusters(self):
        sample = planning_rows()
        self.assertEqual(len(set(PLAN)), 14)
        self.assertEqual(ratio(sample, "cpu", 40)["family_mix95"], [2., 2.])
        self.assertEqual(ratio(sample, "wall", 40)["speedup"], .8)
        sample[2]["V"]["cpu"] = .1
        self.assertGreater(ratio(sample, "cpu", 100)["family_mix95"][1], 2.)

    def test_admission(self):
        sample = planning_rows()
        self.assertTrue(assess(sample, False)["eligible"])
        self.assertFalse(assess(sample[:9], True)["eligible"])
        sample[11]["changed"] = ["program"]
        self.assertFalse(assess(sample, False)["eligible"])
        with self.assertRaises(ValueError):
            assess(sample[:-1], False)
        sample = planning_rows()
        for r in sample[:7]:
            r["V"]["cpu"] = 2.2
        for r in sample[7:]:
            r["B"]["cpu"] = 100.
        r = assess(sample, False)
        self.assertGreater(r["cpu"]["speedup"], 1.5)
        self.assertFalse(r["eligible"])

    def test_budget(self):
        job = SimpleNamespace(case={"block":"a"}, variant="V")
        row = dict(mode="plan", task="cup", seed=PLAN[0], block="a", configuration="V", source="f",
                   wall=1., cpu=.8, calls=11, checks=7, planned=False, program=None, duration=None,
                   gap=None, screen=None, notes=None, effort=None, room="r"*64, rng="c"*64,
                   assets="a"*64, witnesses="w"*64,
                   cache=dict(point_hits=1, point_misses=5, checks_reused_in_lines=3))
        audit_plan(job, row, "f")
        for changes in (dict(calls=10), dict(checks=8), dict(program="a"*64),
                        dict(cpu=float("nan")), dict(source="x"), dict(task="plate")):
            with self.assertRaises(ValueError):
                audit_plan(job, {**row, **changes}, "f")
