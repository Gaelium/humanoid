"""The plan of a claim about candidate 8 (plant/claimed8.py, plant/claim8.json): the comparisons of the brief in their order, no set drawn or named, and chances that are reckoned from the counts of the trials."""
import json
import re
import unittest
from unittest import mock

import numpy as np

from plant import candidate6, candidate8, claimed8 as c, trial7, trial8
from score import compare, conditions, sets

plain = lambda x: json.loads(json.dumps(x))


class Plan(unittest.TestCase):
    def test_the_four_comparisons_of_the_brief_and_no_set(self):
        z = json.loads(c.FILE.read_text())
        self.assertEqual([(x["condition"], x["column"]) for x in z["order"]], [("firstbuild", "delivered with touch"), ("firstbuild-turned", "delivered with touch"), ("firstbuild", "delivered with touch and no press above 10 N"), ("mid", "delivered with touch")])
        self.assertEqual({(x["candidate"], x["against"]) for x in z["order"]}, {("candidate", "round6")})
        self.assertEqual(z["sides"], plain(dict(round6=candidate8.ARMS["r6"], candidate=candidate8.ARMS["r8"])))
        self.assertEqual(z["sides"]["round6"]["planner"], plain(candidate6.PLANNER["camera"]))
        self.assertIn("NOT RUN, no set is drawn or named", z["about"])
        self.assertEqual({k: (x["names"], x["jobs"], x["targets"]) for k, x in z["sets"].items()}, {"450": (None, 900, dict(mid=405, firstbuild=382)), "600": (None, 1200, dict(mid=540, firstbuild=510))})
        for n in (450, 600):
            text = c.say(n)
            self.assertEqual(z["sets"][str(n)]["say"], text)
            places = [text.index(f"({k}) {a}, {b}") for k, (a, b) in enumerate(c.ORDER, 1)]
            self.assertEqual(places, sorted(places))
            for x in ("5 percent", "in this fixed order", "the wrong way round, ends the list", f"{n} requests"):
                self.assertIn(x, text)
        self.assertNotRegex(json.dumps(z), r"once\d")                       # no set has a name here
        self.assertEqual((z["rules"], z["job"]["timeout"]), (c.RULES, 7200))
        for x in ("after one retry counts against the candidate", "Nobody reads a set before all", "named with its cause"):
            self.assertIn(x, " ".join(c.RULES))

    def test_its_list(self):
        jobs = [*c.jobs("a set without a name")]
        self.assertEqual((len(jobs), len({json.dumps(p, sort_keys=True) for p in jobs})), (300, 300))
        self.assertEqual({tuple(p["conditions"]) for p in jobs}, {("none", "mid", "firstbuild", "firstbuild-high", "mid-turned", "firstbuild-turned")})
        self.assertTrue({*jobs[0]["conditions"]} <= {*conditions.CONDITIONS})
        self.assertEqual([{k: p[k] for k in ("options", "planner")} for p in jobs[:2]], [candidate8.ARMS["r6"], candidate8.ARMS["r8"]])
        self.assertFalse(any("claim" in p for p in jobs))
        with mock.patch.object(sets, "read", side_effect=AssertionError("asked a request set")), mock.patch.object(sets, "request", side_effect=AssertionError("asked a request set")):
            self.assertEqual(len([*c.jobs("x")]), 300)


class Chance(unittest.TestCase):
    def test_the_counts_are_those_of_the_trials(self):
        for key, kind in (("chance_by_fresh_trials", "first"), ("chance_by_the_same_requests_with_other_errors", "again")):
            for step, n in json.loads(c.FILE.read_text())[key]["counts"].items():
                z = (trial7 if step in trial7.STEPS else trial8).known(step)
                of = z["counts"] if kind == "first" else z["again"]["counts"]
                self.assertEqual((n["looked"], n["ran"]), (z["looked"], len(z["run"])), step)
                for at, name in ((0, "firstbuild"), (1, "firstbuild-turned"), (3, "mid")):
                    x = of.get(name) or of[name.removesuffix("-turned")]
                    self.assertEqual((n["won"][at], n["lost"][at]), (len(x["won"]), len(x["lost"])), (step, name))
                x = of["firstbuild"]                                        # delivered and not above 10 N
                self.assertEqual(n["won"][2] - n["lost"][2], (x["after"] - x["above_10N"][1]) - (x["before"] - x["above_10N"][0]), step)

    def test_two_changes_of_one_request_add_up_to_one_at_most(self):
        at = lambda *x: int(c.where(x))
        self.assertEqual(c.CELLS[at(1, 0, -1, 0)].tolist(), [1, 0, -1, 0])
        self.assertEqual(c.SUM[at(1, 0, -1, 0), at(1, -1, 1, 0)], at(1, -1, 0, 0))

    def test_a_new_set_is_put_together_as_the_text_says(self):
        still, win = [0, 0, 0, 0], [1, 1, 1, 0]
        z = dict(sight=(60, 0, [win] + [still] * 9), **{k: (10, 0, [still] * 5) for k in c.STEPS})
        self.assertAlmostEqual(c.rates(c.shares(z))[0][0], .1 * 14 / 15)                    # nothing on shelves
        self.assertAlmostEqual(float(c.shares(z).sum()), 1.)
        z["loft"] = 60, 0, [win] * 6                                                        # acts on 1 scrubber in 10 and wins each of these
        self.assertAlmostEqual(c.rates(c.shares(z))[0][0], (13 * .1 + 1 - .9 * .9) / 15)
        z["sight"] = 60, 30, z["sight"][2]                                                  # half of all requests have no plan
        self.assertAlmostEqual(c.rates(c.shares(z))[1][0], (13 * .05 + 1 - .95 * .9) / 15)
        self.assertEqual(c.rates(c.shares(z))[3], (0., 0.))

    def test_the_chance_is_that_of_the_exact_test_and_the_order_counts(self):
        p = np.zeros(len(c.CELLS))
        p[c.where([1, 0, 1, 0])], p[c.where([-1, 0, 0, 0])], p[c.where([0, 1, 0, 1])] = .04, .01, .015
        p[c.where([0] * 4)] = 1 - p.sum()
        with mock.patch.object(c, "DRAWS", 4000):
            got, less = (c.chance(lambda rng: p, 450, x) for x in (1., 2 / 3))
        for (alone, _), (w, l) in zip(got, c.rates(p)):
            self.assertAlmostEqual(alone, compare.power(450, w + l, w - l), delta=.03)
        w = .01 + .03 * 2 / 3                                                               # a third less to gain: .03 of all, so .02 are left
        self.assertAlmostEqual(less[0][0], compare.power(450, w + .01, w - .01), delta=.03)
        self.assertTrue(all(b <= a for a, b in got))
        self.assertEqual([b for _, b in got], sorted((b for _, b in got), reverse=True))
        self.assertFalse(c.comes_out(450)[0, 9])                                            # the wrong way round is no gain
        self.assertTrue(c.comes_out(450)[9, 0])

    def test_the_file_has_what_the_code_reckoned_and_says_what_is_missing(self):
        z = json.loads(c.FILE.read_text())
        for key in ("chance_by_fresh_trials", "chance_by_the_same_requests_with_other_errors"):
            self.assertEqual({*z[key]["chances"]}, {"450", "600"})
            for n, some in z[key]["chances"].items():
                for (alone, _), r in zip(some["as counted"], z[key]["of_1000"]):
                    self.assertAlmostEqual(alone, compare.power(int(n), (r["won"] + r["lost"]) / 1e3, (r["won"] - r["lost"]) / 1e3), delta=.03)
        self.assertTrue({"the gate", "a reader"} <= {*z["missing"]})
        self.assertRegex(" ".join(re.sub(r"\s+", " ", c.__doc__).split()), "no set is drawn or named here")

    def test_the_same_by_the_lists_of_the_gate(self):
        """200 made-up requests. As a first build 10 are won, one of them presses, and 2 are lost, with the turned camera 6 and 2, at mid none changes."""
        won, lost = dict(firstbuild=range(10), **{"firstbuild-turned": range(6)}), {"firstbuild": range(20, 22), "firstbuild-turned": range(20, 22)}
        old = {("dev150", i, k): dict(ok=i >= 10, press=0.) for i in range(200) for k in candidate8.CONDITIONS}
        new = {("dev150", i, k): dict(ok=(i >= 10 or i in won.get(k, ())) and i not in lost.get(k, ()), press=12. if i == 0 else 0.) for i in range(200) for k in c.CONDITIONS}
        half = lambda batch, want: dict(r8={k: r for k, r in new.items() if k[2].endswith("-turned") == (batch == "y")})
        with mock.patch.object(candidate8, "results", half), mock.patch.object(candidate8.candidate7, "stored", lambda: old), mock.patch.object(c, "DRAWS", 3000):
            z = c.size("open", "x", "y")
        n, = z["counts"].values()
        self.assertEqual((n["looked"], n["won"], n["lost"]), (200, [10, 6, 9, 0], [2, 2, 2, 0]))
        self.assertEqual(z["of_1000"][0], dict(won=50., lost=10.))
        self.assertEqual(z["chances"][450]["as counted"][3], (0., 0.))
        for some in z["chances"].values():
            self.assertLessEqual(some["two thirds"][1][0], some["as counted"][1][0])

    def test_the_lists_of_the_gate_have_to_be_finished(self):
        with mock.patch.object(candidate8, "lines", lambda batch: []), self.assertRaisesRegex(ValueError, "x is not finished: 600 of 600"):
            c.size("open", "x", "y")


if __name__ == "__main__":
    unittest.main()
