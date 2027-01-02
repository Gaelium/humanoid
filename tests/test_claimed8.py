"""The claim of candidate 8 (plant/claimed8.py, plant/claim8.json): sentence, order, lists and chances, and its reader on made-up results. No physics, and no room of a once set but of throw-away ones in a temporary folder."""
import contextlib
import copy
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest import mock
import warnings

import numpy as np

from plant import candidate6, candidate8, claimed6, claimed8 as c, trial7, trial8
from robot.home_layout import FULL
from score import compare, conditions, sets
from simq import cli as simq, store
from tests import test_score_sets
from tests.test_claimed6 import COMMIT, result

JOBS = Path(c.__file__).resolve().parent / "jobs"
FOUR, SIX = ["none", "mid", "firstbuild", "firstbuild-high"], ["none", "mid", "firstbuild", "firstbuild-high", "mid-turned", "firstbuild-turned"]
plain = lambda x: json.loads(json.dumps(x))


class Plan(unittest.TestCase):
    def test_the_four_comparisons_in_the_order_of_2_january(self):
        z = json.loads(c.FILE.read_text())
        self.assertEqual([(x["number"], x["condition"], x["column"]) for x in z["order"]], [(1, "firstbuild", "delivered with touch"), (2, "firstbuild", "delivered with touch and no press above 10 N"), (3, "firstbuild-turned", "delivered with touch"), (4, "mid", "delivered with touch")])
        self.assertEqual({(x["candidate"], x["against"]) for x in z["order"]}, {("candidate", "round6")})
        self.assertEqual(z["sides"], plain(dict(round6=candidate8.ARMS["r6"], candidate=candidate8.ARMS["r8"])))
        self.assertEqual(z["sides"]["round6"]["planner"], plain(candidate6.PLANNER["camera"]))
        self.assertEqual(z["sets"], dict(names=["once04", "once05", "once06", "once07"], batches=["once04-r8", "once05-r8", "once06-r8", "once07-r8"], requests=600, jobs=1200, runs=7200))
        self.assertEqual([(x["condition"], x["at_least"]) for x in z["targets"]], [("mid", 540), ("firstbuild", 450), ("firstbuild", 510)])
        self.assertEqual((z["say"], z["rules"], z["decision"], z["job"]), (c.SAY, c.RULES, c.DECISION, dict(entry="score.run:one", timeout=7200, priority=26, conditions=SIX, contacts="all")))
        for x in ("after one retry counts against the candidate", "Nobody reads a set before all", "named with its cause"):
            self.assertIn(x, " ".join(c.RULES))

    def test_the_gate_was_missed_and_what_is_said_of_the_owner(self):
        """The only words of the owner about it that are on record are a question. They stand there in full, and nothing calls them a decision."""
        z = json.loads(c.FILE.read_text())
        self.assertNotIn("only_if", z)
        self.assertEqual(sorted(x.split(":")[1].strip() for x in z["gate"] if x.startswith("MISSED")), ["firstbuild-turned", "mid"])
        self.assertEqual(len(z["gate"]), 7)
        for x in ("missed, in two of its seven bars", 'On 2 January 2027 the owner wrote: "Let\'s check round 8, it seems better despite not hitting targets no?" After that the lead decided to spend them and to claim candidate 8 all the same.',
                  "after the gate was read and before a set was drawn", "The chance of each comparison by the gate was known then", "Round 6 did not run with the turned camera at the gate"):
            self.assertIn(x, c.DECISION)
        self.assertIn("Candidate 8 missed two of the seven bars of its gate, firstbuild-turned and mid. The lead claims it all the same, after the owner asked on 2 January 2027 to check round 8. ", c.SAY)
        self.assertIn("the lead decided after that to claim it all the same", " ".join(c.__doc__.split()))
        for text in (c.SAY, c.DECISION, " ".join(c.__doc__.split()), c.FILE.read_text()):
            for x in ("owner decided", "decision of the owner", "owner's decision"):
                self.assertNotIn(x, text)

    def test_the_sentence_says_the_same(self):
        places = [c.SAY.index(f"({k}) {a}, {b}") for k, (a, b) in enumerate(c.ORDER, 1)]
        self.assertEqual(places, sorted(places))
        self.assertNotIn("(5)", c.SAY)
        for x in (*c.SETS, "600 requests", "outboard155", "broad", "level 5 percent", "in this fixed order", "the wrong way round, ends the list", "mid at least 540", "firstbuild at least 450 of 600 of the brief", "firstbuild at least 510 of our own"):
            self.assertIn(x, c.SAY)
        for x in ("All runs are simulated. ", "The claim is that candidate 8 delivers more requests than the candidate of round 6, in this fixed order", "above 10 N over none, mid, firstbuild and firstbuild-high together are not more than those of round 6 is reported as reached or missed by the count alone, without an interval, and is no test"):
            self.assertIn(x, c.SAY)
        self.assertNotIn("presses", c.SAY)                                                  # they are reached or missed, by rule 6, and not among the secondary numbers
        self.assertFalse(set('"$`\\\n') & set(c.SAY))                                      # it goes through a shell
        self.assertEqual(c.SAY, c.SAY.strip())

    def test_its_four_lists(self):
        with mock.patch.object(sets, "read", side_effect=AssertionError("asked a request set")), mock.patch.object(sets, "request", side_effect=AssertionError("asked a request set")):
            all_ = {name: [*c.jobs(name)] for name in c.SETS}
        for name, jobs in all_.items():
            self.assertEqual([json.loads(x) for x in (JOBS / f"claim-r8-{name}.jsonl").read_text().splitlines()], plain(jobs))
            self.assertEqual((len(jobs), len({sets.print_of(p) for p in jobs}), {p["index"] for p in jobs}, {p["set"] for p in jobs}), (300, 300, {*range(150)}, {name}))
            self.assertEqual([dict(p, set="x") for p in jobs], [dict(p, set="x") for p in all_["once04"]])
            self.assertEqual(({tuple(p["conditions"]) for p in jobs}, {p["contacts"] for p in jobs}, {p["controller"] for p in jobs}), ({tuple(SIX)}, {"all"}, {"camera"}))
            self.assertFalse(any("claim" in p for p in jobs))
        self.assertTrue({*SIX} <= {*conditions.CONDITIONS})
        self.assertEqual([{k: p[k] for k in ("options", "planner")} for p in jobs[:2]], [candidate8.ARMS["r6"], candidate8.ARMS["r8"]])
        gate = {json.dumps({k: v for k, v in p.items() if k not in ("set", "index", "conditions")}, sort_keys=True) for p in [*candidate8.full(), *candidate8.turned()]}
        self.assertEqual(gate, {json.dumps({k: v for k, v in jobs[1].items() if k not in ("set", "index", "conditions")}, sort_keys=True)})      # candidate 8 as the gate ran it
        with self.assertRaisesRegex(ValueError, "The claim is about once04, once05, once06 and once07"):
            next(c.jobs("once01"))

    def test_what_the_shell_gets(self):
        self.assertEqual(shell(c, "say"), c.SAY + "\n")
        self.assertEqual(shell(c, "jobs", "once06"), (JOBS / "claim-r8-once06.jsonl").read_text())
        self.assertEqual(shell(c, "jobs", "once01"), "REFUSED. The claim is about once04, once05, once06 and once07")
        self.assertIn("REFUSED. The list of which set", shell(c, "jobs"))
        self.assertIn("REFUSED. size, size first", shell(c, "size", "second"))


def shell(module, *a):
    """What a command prints, and what it stops with."""
    out = io.StringIO()
    with mock.patch("sys.argv", ["x", *map(str, a)]), contextlib.redirect_stdout(out):
        try:
            module.main()
        except SystemExit as stop:
            return f"{out.getvalue()}{stop}"
    return out.getvalue()


class Chance(unittest.TestCase):
    def test_the_counts_are_those_of_the_trials(self):
        for key, kind in (("chance_by_fresh_trials", "first"), ("chance_by_the_same_requests_with_other_errors", "again")):
            for step, n in json.loads(c.FILE.read_text())[key]["counts"].items():
                z = (trial7 if step in trial7.STEPS else trial8).known(step)
                of = z["counts"] if kind == "first" else z["again"]["counts"]
                self.assertEqual((n["looked"], n["ran"]), (z["looked"], len(z["run"])), step)
                for at, name in ((0, "firstbuild"), (2, "firstbuild-turned"), (3, "mid")):
                    x = of.get(name) or of[name.removesuffix("-turned")]
                    self.assertEqual((n["won"][at], n["lost"][at]), (len(x["won"]), len(x["lost"])), (step, name))
                x = of["firstbuild"]                                        # delivered and not above 10 N
                self.assertEqual(n["won"][1] - n["lost"][1], (x["after"] - x["above_10N"][1]) - (x["before"] - x["above_10N"][0]), step)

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
        p[c.where([1, 1, 0, 0])], p[c.where([-1, 0, 0, 0])], p[c.where([0, 0, 1, 1])] = .04, .01, .015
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
        for key in ("chance_by_the_gate", "chance_by_fresh_trials", "chance_by_the_same_requests_with_other_errors"):
            self.assertEqual(z[key]["requests"], 600)
            for (alone, _), r in zip(z[key]["chances"]["as counted"], z[key]["of_1000"]):
                self.assertAlmostEqual(alone, compare.power(600, (r["won"] + r["lost"]) / 1e3, (r["won"] - r["lost"]) / 1e3), delta=.03)
        self.assertEqual(z["missing"], ["the sets, which only the lead draws, claims and opens"])
        self.assertIn("two separate agents on 2 January 2027 at commit c9280b5a, and by two again at b76a3d4f", z["read"])

    def test_what_the_change_of_the_order_does(self):
        """The numbers of DECISION: the comparison without presses, third in the order of 31 December and second now, by the counts of the gate and by the trials on fresh requests."""
        for x in ("comes out in only about 45 of 100 claims", "comes out in 99 or more", "in about 97 of 100 in the new order and in about 45 in the old one", "Those counts come from the four sets that the authors of the steps know",
                  "on fresh requests the change does less: about 88 of 100 in the new order and about 72 in the old one"):
            self.assertIn(x, c.DECISION)
        z = json.loads(c.FILE.read_text())
        old = copy.deepcopy(z)
        for how, _ in old["chance_by_the_gate"]["changes"]:
            how[1], how[2] = how[2], how[1]
        with mock.patch.object(c, "DRAWS", 6000), mock.patch.object(c, "FILE", mock.Mock(read_text=lambda: json.dumps(old))):
            before = c.size()["chances"]["unsure"]
        self.assertAlmostEqual(before[1][0], .45, delta=.03)
        self.assertAlmostEqual(before[2][1], .45, delta=.03)
        self.assertEqual([x[k] for x, k in zip(z["chance_by_the_gate"]["chances"]["unsure"][1:3], (1, 0))], [.97, .45])
        # third in the old order, it is claimed if (1), (2) and (3) all come out: as often as (3) is claimed in the new one
        self.assertEqual([x[1] for x in z["chance_by_fresh_trials"]["chances"]["unsure"][1:3]], [.88, .72])
        self.assertAlmostEqual(before[2][1], z["chance_by_the_gate"]["chances"]["unsure"][2][1], delta=.03)

    def test_the_chances_in_the_docstring(self):
        z, text = json.loads(c.FILE.read_text()), " ".join(c.__doc__.split())
        gate, fresh = ([round(100 * alone) for alone, _ in z[key]["chances"]["unsure"]] for key in ("chance_by_the_gate", "chance_by_fresh_trials"))
        self.assertEqual((gate[0], fresh[0], fresh[1]), (97, 92, 93))
        self.assertGreaterEqual(gate[1], 99)
        self.assertIn('("unsure", alone: 97 and 99 or more of 100 claims, by the trials on fresh requests 92 and 93)', text)
        self.assertIn("the darker one ({} and {}, by the trials {} and {})".format(*gate[2:], *fresh[2:]), text)

    def test_the_gate_as_the_lead_named_its_chances(self):
        """About 97, 99, 45 and 19 of 100 claims, in the new order, by the 600 requests of the gate."""
        with mock.patch.object(c, "DRAWS", 6000):
            z = c.size()
        n, = z["counts"].values()
        self.assertEqual((n["looked"], n["won"], n["lost"]), (600, [46, 85, 34, 16], [12, 19, 20, 11]))
        for (alone, _), want in zip(z["chances"]["unsure"], (.97, .99, .45, .19)):
            self.assertAlmostEqual(alone, want, delta=.03)
        seen = candidate8.noted()["gate"]["counts"]
        for at, (condition, what) in enumerate(c.ORDER):
            if what == c.TOUCH:
                x = {**seen["all"], **seen["all, turned camera"]}[condition]
                self.assertEqual((n["won"][at], n["lost"][at]), (len(x["won"]), len(x["lost"])))
        with self.assertRaisesRegex(ValueError, "size first, size again"):
            c.size("second")

    def test_the_same_by_the_lists_of_the_gate(self):
        """200 made-up requests. As a first build 10 are won, one of them presses, and 2 are lost, with the turned camera 6 and 2, at mid none changes."""
        won, lost = dict(firstbuild=range(10), **{"firstbuild-turned": range(6)}), {"firstbuild": range(20, 22), "firstbuild-turned": range(20, 22)}
        old = {("dev150", i, k): dict(ok=i >= 10, press=0.) for i in range(200) for k in candidate8.CONDITIONS}
        new = {("dev150", i, k): dict(ok=(i >= 10 or i in won.get(k, ())) and i not in lost.get(k, ()), press=12. if i == 0 else 0.) for i in range(200) for k in SIX}
        half = lambda batch, want: dict(r8={k: r for k, r in new.items() if k[2].endswith("-turned") == (batch == "y")})
        with mock.patch.object(candidate8, "results", half), mock.patch.object(candidate8.candidate7, "stored", lambda: old), mock.patch.object(c, "DRAWS", 3000):
            z = c.size("open", "x", "y")
        n, = z["counts"].values()
        self.assertEqual((n["looked"], n["won"], n["lost"]), (200, [10, 9, 6, 0], [2, 2, 2, 0]))
        self.assertEqual(z["of_1000"][0], dict(won=50., lost=10.))
        self.assertEqual(z["chances"]["as counted"][3], (0., 0.))
        self.assertLessEqual(z["chances"]["two thirds"][2][0], z["chances"]["as counted"][2][0])
        kept = json.dumps(dict(chance_by_the_gate=json.loads(json.dumps(z))))                # what write keeps of it gives the same without the lists
        with mock.patch.object(c, "FILE", mock.Mock(read_text=lambda: kept)), mock.patch.object(c, "DRAWS", 3000):
            self.assertEqual(plain(c.size()), plain(z))

    def test_the_lists_of_the_gate_have_to_be_finished(self):
        with mock.patch.object(candidate8, "lines", lambda batch: []), self.assertRaisesRegex(ValueError, "x is not finished: 600 of 600"):
            c.size("open", "x", "y")


def entry(name, say=c.SAY, commit=COMMIT):
    return dict(kind="once", sha256="0", cases=150, bytes=1, claim=claimed6.number(name, commit, c), commit=commit, say=say, at="now")


class Reader(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.root = Path(d.name)
        self.index = {name: entry(name) for name in c.SETS}
        for p in (mock.patch.object(compare, "detectable", lambda *a: 0.), mock.patch.object(compare, "DRAWS", 1000), mock.patch.object(sets, "listed", lambda: self.index),
                  mock.patch.object(claimed6, "differing", lambda commit, *more: [])):
            p.start()
            self.addCleanup(p.stop)

    def lines(self, won, press=lambda p: 0., names=c.SETS, commit=COMMIT):
        """Finished jobs of all four lists. ``won``(set, index, side, condition)"""
        return [result(dict(p, set=name, claim=self.index.get(name, {}).get("claim")), lambda side, k: won(name, p["index"], side, k), press(p), commit, c.SIDES) for name in names for p in c.jobs("once04")]

    def file(self, lines, name="batch"):
        path = self.root / name
        path.write_text("\n".join(map(json.dumps, lines)))
        return str(path)

    def refused(self, lines, why):
        with self.assertRaisesRegex(ValueError, why):
            claimed6.gather([self.file(lines)], c, c.twice)

    OLD = {"none": 140, "mid": 134, "firstbuild": 110, "firstbuild-high": 120, "mid-turned": 134, "firstbuild-turned": 110}
    NEW = {"none": 140, "mid": 137, "firstbuild": 121, "firstbuild-high": 122, "mid-turned": 136, "firstbuild-turned": 116}

    @classmethod
    def usual(cls, name, i, side, k):
        """Of each set a side delivers the first requests, as many as stand above, and candidate 8 loses number 3 each time."""
        return i < cls.OLD[k] if side == "round6" else i < cls.NEW[k] and i != 3

    @staticmethod
    def hard(p):
        """Round 6 presses in 10 requests of each set."""
        return 14. if p["planner"] == c.SIDES["round6"]["camera"]["planner"] and 50 <= p["index"] < 60 else 0.

    def test_what_it_prints_for_a_claim(self):
        lines = self.lines(self.usual, self.hard)
        files = [self.file(lines[300 * k:300 * (k + 1)], f"b{k}") for k in range(4)]
        text, data = c.report(files)
        for x in ("7200 simulated runs of once04, once05, once06 and once07 from ", "NOT THE BATCHES OF THE CLAIM, which is read from once04-r8, once05-r8, once06-r8 and once07-r8: this is a rerun",
                  f"claims {', '.join(self.index[k]['claim'] for k in c.SETS)}: {c.SAY}\n",
                  f"\n{c.DECISION}. Missed: firstbuild-turned: 507 of 600 with touch, at least 513 asked for, round 6 had 493; mid: 535 of 600 with touch, at least 538 asked for, round 6 had 530. Met: 5 of 7\n",
                  "\n(1) firstbuild, delivered with touch, candidate 8 against the candidate of round 6: 440 -> 480 of 600, won 44, lost 4, p = ",
                  "\n(2) firstbuild, delivered with touch and no press above 10 N, candidate 8 against the candidate of round 6: 400 -> 480 of 600, won 84, lost 4, p = ",
                  "\n(3) firstbuild-turned, delivered with touch, candidate 8 against the candidate of round 6: 440 -> 460 of 600, won 24, lost 4, p = ",
                  "\n(4) mid, delivered with touch, candidate 8 against the candidate of round 6: 536 -> 544 of 600, won 12, lost 4, p = ",
                  "lost once04 [3], once05 [3], once06 [3], once07 [3]; with the turned camera 400 -> 460 of 600", "\nWhat stands: (1), (2), (3)\n",
                  "  mid         544 of 600 (turned camera 540), target 540, of the brief: REACHED. 95% by request", "  firstbuild  480 of 600 (turned camera 460), target 450, of the brief: REACHED. 95% by request",
                  "  firstbuild  480 of 600 (turned camera 460), target 510, our own, of 31 December 2026: MISSED. 95% by request",
                  "  delivered runs above 10 N over the four conditions without the turned camera: 160 -> 0 of 2400, not more than round 6: REACHED",
                  "\nnone: 4 of 600\n  LOST", f"  LOST {FULL[3]} once05 3, no step acts. Now: no_path, 0.0 s refused: no_path\n", "Runs that the controller cut short without breaking: none\nNo program of round 6 broke, so",
                  "\n(4) mid, delivered with touch, not claimed: 536 -> 544 of 600", "; with the turned camera 536 -> 540 of 600, won 8, lost 4\n", "reread acted on no request",
                  "camera, round6, the two with the turned camera: in 80 of 1200 runs the article was delivered and pressed above 10 N",
                  "\nWhat stands: (1), (2), (3)\nON THE ROBOT AS DRAWN, which is no part of this claim, candidate 8 delivers fewer without injected errors: 51 -> 48 of 60 development requests. That one has the printed hand, the heavier wrist",
                  "Met: 5 of 7\n\nEVERYTHING HERE IS SIMULATED. Neither controller has ever run on a real robot, and the robot of this claim has not been built\n\nPRIMARY, in the fixed order\n", "dishes with 11, bins with 16, cartons with 20", "nothing can break"):
            self.assertIn(x, text)
        for x in ("NO CLAIM", "Left out", "NO RUN OF ITS OWN", "If those of round 6"):
            self.assertNotIn(x, text)
        self.assertEqual((data["stands"], data["copies"], data["broke"], data["left_out"], list(data["claims"])), ([1, 2, 3], 0, 0, 0, [*c.SETS]))
        self.assertEqual({k: [(x["set"], x["index"]) for x in xs] for k, xs in data["lost"].items()}, {k: [(name, 3) for name in c.SETS] for k in SIX})
        self.assertEqual((data["lost_by_a_press"], data["on_the_robot_as_drawn"]), ({k: [] for k in SIX}, dict(no_part_of_the_claim=True, condition="none", round6=51, candidate=48, of=60)))
        first = next(x for x in text.splitlines() if x.startswith("(1) firstbuild"))
        self.assertTrue(first.endswith("; with the turned camera 440 -> 460 of 600, won 24, lost 4"), first)        # in the same sentence, behind the count that is tested
        self.assertLess(first.index("p = "), first.index("turned"))
        more = {(z["group"], z["what"]): (z["a"], z["b"], z["n"]) for z in data["secondary"]}
        self.assertEqual({what for group, what in more if group == c.TOUCH}, {"none", "firstbuild-high", "mid-turned"})
        self.assertEqual({what for group, what in more if group == c.GENTLE}, {*SIX} - {"firstbuild"})
        for column in ("delivered", "strict"):
            self.assertEqual({what for group, what in more if group == column}, {*SIX})
        self.assertEqual(more[c.TOUCH, "none"], (560, 556, 600))
        self.assertEqual(more["(2) firstbuild, delivered with touch and no press above 10 N, by set", "once07"], (100, 120, 150))
        self.assertEqual(sum(more["(1) firstbuild, delivered with touch, by rooms", x][2] for x in ("familiar", "unfamiliar")), 600)
        self.assertEqual(json.loads(json.dumps(data))["comparisons"][1]["column"], c.GENTLE)
        with mock.patch.object(c, "BATCHES", tuple(files[::-1])):
            self.assertNotIn("this is a rerun", c.report(files)[0])

    def test_the_list_ends_at_the_first_that_does_not_come_out(self):
        for name, firstbuild, word in (("none", 112, "NOT SIGNIFICANT: THE LIST ENDS HERE"), ("worse", 90, "delivers LESS: THE LIST ENDS HERE")):
            with self.subTest(name), mock.patch.dict(self.NEW, {"firstbuild": firstbuild, "mid": 149}):
                _, found, kinds, *_ = claimed6.gather([self.file(self.lines(self.usual, self.hard))], c)
                out, stands, all_ = c.primary(found, kinds)
                self.assertEqual(stands, [])
                self.assertIn(word, "\n".join(out))
                self.assertEqual([x.endswith("NOT CLAIMED, because the list ended above. Its numbers stand below") for x in out[-3:]], [True] * 3)
                self.assertLess(all_[4]["p"], .05)                                          # it would have come out
                self.assertIn("; with the turned camera 440 -> 460 of 600", out[0])         # whatever comes of it

    def test_what_only_the_column_without_presses_loses_is_named_too(self):
        """Candidate 8 delivers 5 and 120 of each set with a press. Round 6 delivers 5 gently everywhere and 120 in some conditions, not as a first build, and 50 to 59 with a press of its own."""
        mine = lambda p: p["planner"] == c.SIDES["candidate"]["camera"]["planner"]
        lines = self.lines(self.usual, lambda p: 18.1 if mine(p) and p["index"] in (5, 120) else self.hard(p))
        for r in lines[2 * 5 + 1]["record"]["runs"]:
            r["metrics"]["press"].update(thing="board", t=31.25, phase="Land")
        text, data = c.report([self.file(lines)])
        self.assertEqual({k: [(x["set"], x["index"], x["press_N"]) for x in xs] for k, xs in data["lost_by_a_press"].items()}, {k: [(name, i, 18.1) for name in c.SETS for i in ((5, 120) if self.OLD[k] > 120 else (5,))] for k in SIX})
        self.assertIn(f"\nfirstbuild: 4 of 600\n  PRESSED {FULL[5]} once04 5, no step acts. Now: delivered, 18.1 N on board at 31.2 s in Land\n  PRESSED {FULL[5]} once05 5, no step acts. Now: delivered, 18.1 N\n", text)
        old = {(x["params"]["set"], x["params"]["index"]) for x in lines if not mine(x["params"]) and self.hard(x["params"])}
        self.assertEqual(data["comparisons"][1]["losses"], len(data["lost_by_a_press"]["firstbuild"]) + sum((x["set"], x["index"]) not in old for x in data["lost"]["firstbuild"]))      # every loss of (2) has its cause in the text

    def queued(self, lines, lost):
        """As the queue writes them: a line for every try. ``lost``: {place in the list: how its first tries ended}"""
        out = []
        for i, x in enumerate(lines):
            out += [dict(x, batch="b", job=i, status=s, record=None, error=f"{s} at last") for s in lost.get(i, ()) if s != "done"] + [dict(x, batch="b", job=i)] * ("done" in lost.get(i, ("done",)))
        return self.file(out)

    def test_a_job_without_a_result_and_a_program_that_breaks(self):
        """Both sides deliver request 4 of once04 in every condition, and none delivers 149."""
        lines, twice, (old, new) = self.lines(self.usual), ("timeout", "error"), range(2)   # the two jobs of a request
        self.refused_queue(lines, {2 * 4 + new: ("timeout",)}, "1 jobs left no result, the first: timeout")
        text, data = c.report([self.queued(lines, {2 * 4 + new: twice, 2 * 149 + old: twice, 2 * 9 + old: ("timeout", "done")})])
        self.assertEqual([(z["a"], z["b"]) for z in data["comparisons"]], [(441, 479), (441, 479), (441, 459), (537, 543)])
        self.assertIn("NO RESULT AFTER ONE RETRY, 2 jobs. They count against the candidate in each of their conditions and every column, and stand under refused: camera candidate, once04 4 (timeout, then error); camera round6, once04 149 (timeout, then error)\n", text)
        self.assertIn("Tried more than once, 1 jobs, whose last result counts: camera round6, once04 9 (timeout, then done)\n", text)
        for k in SIX:
            self.assertEqual([(x["index"], x["cause"], x["first"]) for x in data["lost"][k] if x["set"] == "once04"], [(3, "no_path", "0.0 s refused: no_path"), (4, "no result", "the job has no result"), (149, "no_path", "0.0 s refused: no_path")])
        _, data = c.report([self.queued(lines, {2 * 4 + new: (*twice, "done")})])            # a third try is no way out
        self.assertEqual(data["comparisons"][0]["b"], 479)
        for r in lines[2 * 149 + old]["record"]["runs"] + lines[2 * 148 + new]["record"]["runs"]:
            r["metrics"]["broke"] = "planner"
        for r in lines[2 * 147 + new]["record"]["runs"][2:3]:
            r["cause"] = "controller"                                                       # it stopped itself and did not break
        text, data = c.report([self.file(lines)])
        self.assertEqual((data["broke"], data["comparisons"][0]["a"], data["stands_if_broken_had_delivered"]), (12, 440, [1, 2, 3]))
        self.assertIn("Programs that broke inside finished jobs, a failure of their side: camera round6 6, camera candidate 6; ", text)
        self.assertIn("If those of round 6 had delivered instead, which is not the claim:\n  (1) 441 -> 480 of 600, won 44, lost 5", text)
        self.assertIn("Runs that the controller cut short without breaking: candidate, once04 147, firstbuild\n", text)
        self.assertNotIn("No program of round 6 broke", text)

    def refused_queue(self, lines, lost, why):
        with self.assertRaisesRegex(ValueError, why):
            claimed6.gather([self.queued(lines, lost)], c, c.twice)

    def test_what_is_refused(self):
        good = self.lines(self.usual)
        claimed6.gather([self.file(good)], c, c.twice)
        change = lambda f, i=700: [f(copy.deepcopy(x)) if k == i else x for k, x in enumerate(good)]

        def run(**new):
            def f(x):
                for r in x["record"]["runs"]:
                    r.update({k: v for k, v in new.items() if k != "claim"})
                    r["request"].update({k: v for k, v in new.items() if k == "claim"})
                return x
            return f
        for some, names in ((good[:300], "once04"), (good[:900], "once04, once05, once06"), (good[300:], "once05, once06, once07")):
            self.refused(some, f"once04, once05, once06 and once07 together, and these are runs of {names}. No set is read without the others")
        self.refused(good[1:], "Not complete. Missing: 1 of 150 requests of once04, round6, camera, none; 1 of 150 requests of once04, round6, camera, mid;")
        self.refused(change(lambda x: dict(x, status="timeout", record=None)), "1 jobs left no result, the first: timeout")
        self.refused(change(lambda x: dict(x, record=dict(runs=x["record"]["runs"][1:]))), "Missing: 1 of 150 requests of once06, round6, camera, none")
        self.refused(change(run(hand="slim")), "Not a side of the claim: . runs of camera")
        stranger = lambda **p: result(dict(dict(index=0, controller="camera", conditions=["none"]), **p), lambda *a: True, sides=c.SIDES)
        self.refused([*good, stranger(set="dev150", **c.SIDES["round6"]["camera"])], "these are runs of dev150, once04, once05, once06, once07")
        self.refused([*good, stranger(set="once04", claim=self.index["once04"]["claim"])], "Not a side of the claim: 1 runs of camera")
        self.refused([*good, good[0]], "is there twice")
        self.refused(change(run(claim=None)), "6 of 1800 runs don't carry claim once06-")
        self.refused(change(lambda x: dict(x, commit="b" * 40)), "6 of 1800 runs don't carry claim once06-.* or are not from its commit")
        other = dict(entry("once06"), claim="once06-000000000000")
        for new, why in ((other, "don't carry claim"), (entry("once06", say="Another claim"), "once06 was opened for another claim: Another claim"), ({k: v for k, v in entry("once06").items() if k in ("kind", "sha256", "cases", "bytes")}, "names no claim on once06"),
                         (entry("once06", say=claimed6.SAY), "once06 was opened for another claim")):
            with mock.patch.dict(self.index, once06=new):
                self.refused(good, why)
        for new, why in ((other, "once06 was opened with another sentence or another list than those of this plan"), (entry("once06", commit="b" * 40), "The four sets were opened for two commits: once04 for aaaaaaaaa, once05 for aaaaaaaaa, once06 for bbbbbbbbb, once07 for aaaaaaaaa")):
            with mock.patch.dict(self.index, once06=new):                                    # the runs belong to that claim, but the claim is not this one
                self.refused([dict(x, commit=self.index[x["params"]["set"]]["commit"]) for x in self.lines(self.usual)], why)
        with mock.patch.object(claimed6, "differing", lambda commit, *more: [*more]):
            self.refused(good, "Not the code of the claimed commit aaaaaaaaa: plant/claim8.json, plant/plan8.json, plant/jobs/r8/candidate8.json. Read the claim in a checkout")

    def test_the_dry_run_and_why_the_claim_can_not_go_that_way(self):
        """Round 6 has no run with the turned camera on the development sets."""
        def less(lines):
            for x in lines:
                if x["params"]["planner"] == c.SIDES["round6"]["camera"]["planner"]:
                    x["record"]["runs"] = x["record"]["runs"][:4]
            return lines
        self.refused(less(self.lines(self.usual)), "Not complete. Missing: 150 of 150 requests of once04, round6, camera, mid-turned; 150 of 150 requests of once04, round6, camera, firstbuild-turned")
        names = "dev150", "once01", "once02", "once03"
        self.index = {k: dict(kind="development", cases=150, sha256="0", say="what it was for") for k in names}
        lines = less(self.lines(self.usual, self.hard, names, "c" * 40))
        text, data = c.report([self.file([*lines, result(dict(set="once01", index=0, conditions=["none"], controller="known"), lambda *a: True, sides=c.SIDES)])])
        self.assertIn("6000 simulated runs of dev150, once01, once02 and once03 from ", text)
        self.assertIn("NO CLAIM. dev150, once01, once02 and once03 are development sets", text)
        self.assertIn("THE TURNED CAMERA OF ROUND 6 IS NO RUN OF ITS OWN HERE: 1200 of its runs at mid and firstbuild stand there a second time", text)
        self.assertIn("As a claim nothing does, because of the sets", text)
        self.assertEqual((data["claims"], data["left_out"], data["copies"], [(z["a"], z["b"]) for z in data["comparisons"]]), (None, 1, 1200, [(440, 480), (400, 480), (440, 460), (536, 544)]))
        with self.assertRaisesRegex(ValueError, "dev150, round6, camera, mid-turned"):
            claimed6.gather([self.file(lines)], c)                                          # without twice nothing is filled in
        self.refused(lines[:600], "Neither once04, once05, once06 and once07 nor four development sets, on which the plan can be tried: dev150, once01")
        self.index["once01"]["kind"] = "once"                                               # a set that is shut is no development set
        self.refused(lines, "nor four development sets")

    def test_a_lost_request_is_named_with_what_happened(self):
        lines = self.lines(self.usual)
        x = lines[2 * 3 + 1]["record"]["runs"][2]
        x.update(executed=True, refusal=None, cause="reaching", event_s={}, metrics=dict(end_s=9., way=dict.fromkeys(("pushed_mm", "turned_deg", "dragged_mm", "slid_mm", "scrapes"), 0.), hits=[], press=dict(push_N=0., peak_N=0.),
                                                                             controller=dict(sight=dict(looks=[dict(used=True)]))))
        _, found, *_ = claimed6.gather([self.file(lines)], c)
        z = c.losses(found)["firstbuild"][0]
        self.assertEqual((z["set"], z["index"], z["cause"], z["acts"]), ("once04", 3, "reaching", ["sight"]))
        self.assertIn("9.0 s", z["first"])


class Lead(unittest.TestCase):
    """The way of the lead by the lines of the docstring, from the draw to the development sets, with four throw-away sets of 15 requests in a throw-away checkout with a throw-away queue. The results are made up."""
    setUp, at, git, commit = (getattr(test_score_sets.Once, k) for k in ("setUp", "at", "git", "commit"))
    NAMES = dict(once04="tryfour", once05="tryfive", once06="trysix", once07="tryseven")
    LINES = dict(draw="python -m score.sets once once04", ready="python -m plant.claimed8 ready REV", folder="mkdir -p FOLDER && test -w FOLDER",
                 claim='python -m score.sets claim once04 --commit REV --jobs plant/jobs/claim-r8-once04.jsonl --say "$(python -m plant.claimed8 say)" --out FOLDER/once04.jsonl',
                 submit="python -m simq submit --batch once04-r8 --track pkg3 --commit REV --entry score.run:one --timeout 7200 --priority 26 --jobs FOLDER/once04.jsonl",
                 wait="python -m simq wait once04-r8", errors="python -m plant.claimed8 errors once04-r8", retry="python -m simq retry once04-r8", read="python -m plant.claimed8 read once04-r8 once05-r8 once06-r8 once07-r8 --out FILE", retire="python -m score.sets retire once04")

    def do(self, step, name="once04", **words):
        """One line of the docstring, for one set, with other names, as Python reads it."""
        line = self.LINES[step].replace('"$(python -m plant.claimed8 say)"', "SAY")
        line = line.replace("once04", name) if step != "read" else line
        for old, new in self.NAMES.items():
            line = line.replace(old, new)
        words = dict({k: str(v) for k, v in words.items()}, SAY=c.SAY)
        args = [str(self.root / x) if x.startswith("plant/jobs/") else words.get(x) or x.replace("FOLDER", words.get("FOLDER", "FOLDER")) for x in line.split()[2:]]
        warnings.simplefilter("ignore", ResourceWarning)                                    # simq leaves the list that it read to be closed by Python
        return shell({"score.sets": sets, "simq": simq, "plant.claimed8": c}[args[0]], *args[1:])

    def test_the_lines_of_the_docstring(self):
        text = " ".join(c.__doc__.split())
        places = [text.index(x) for x in self.LINES.values()]
        self.assertEqual(places, sorted(places))                                            # in this order, the folder before the claim: without it a claim spends a set and writes no list
        for x in ("THAT COMMIT IS REV, for all four sets", "go on only if it prints: four sets, shut", "EVERY JOB HAS TWO TRIES, AND THE FIRST TWO DECIDE", "ALTHOUGH THE QUEUE ITSELF NAMES simq results"):
            self.assertIn(x, text)

    def work(self, db, ends=lambda p: "done", most=999):
        """The queue, played."""
        while most and (row := store.claim(db, "m", 0)):
            most -= 1
            p = json.loads(row["params"])
            how, record = ends(p), result(p, lambda side, k: p["index"] < (9 if side == "round6" else 14), sides=c.SIDES)["record"]
            for r in record["runs"]:
                r["request"]["seed"] = None                                                 # the true one is in the shut set
            store.finish(db, row, "m", 0, how, 1., dict(record=record) if how == "done" else dict(record=None, error="made up"))

    def begin(self):
        """Four throw-away sets, drawn and committed. -> (the commit, the folder for the claimed lists, which is not there yet, the file of the reading)"""
        mine, work = tuple(self.NAMES.values()), self.root.parent
        for p in (mock.patch.multiple(c, SETS=mine, REQUESTS=15, BATCHES=tuple(f"{k}-r8" for k in mine)), mock.patch.object(compare, "DRAWS", 1000), mock.patch.object(compare, "detectable", lambda *a: 0.),
                  mock.patch.multiple(store, HOME=work / "simq", REPO=self.root)):
            p.start()
            self.addCleanup(p.stop)
        (self.root / "plant/jobs").mkdir(parents=True)
        for other in mine:
            (self.root / f"plant/jobs/claim-r8-{other}.jsonl").write_text(shell(c, "jobs", other))
        draw = sets.draw
        with mock.patch.object(sets, "draw", lambda name, n: draw(name, 15)):
            for name in ("once04", "once05"):
                self.assertIn("15 requests", self.do("draw", name))
            half = self.commit("the draw broke off after two sets")
            self.assertEqual(self.do("ready", REV=half), f"REFUSED. STOP, claim nothing. trysix is not drawn in {half[:9]}; tryseven is not drawn in {half[:9]}")
            self.assertIn("is taken", self.do("draw", "once04"))                            # so the loop goes on with the names that are left
            for name in ("once06", "once07"):
                self.assertIn("15 requests", self.do("draw", name))
        self.assertIn(f"trysix is not drawn in {half[:9]}", self.do("ready", REV="HEAD"))    # drawn and not committed
        return self.commit("four sets and the frozen controller"), work / "lists", work / "out.json"

    def claim_and_submit(self, rev, folder):
        for name, other in self.NAMES.items():                                              # four claims from one commit, and nothing committed between them
            self.assertIn(f"{other} is open for claim {claimed6.number(other, rev, c)} and for nothing else: 30 jobs", self.do("claim", name, REV=rev, FOLDER=folder))
        self.commit("the four claims")
        for name in self.NAMES:
            self.assertIn(f"30 jobs added at {rev[:9]}, priority 26", self.do("submit", name, REV=rev, FOLDER=folder))
        return store.connect()

    def test_what_speaks_against_a_claim(self):
        """Everything that would spend some of the four sets for nothing is found before the first is open."""
        rev, folder, _ = self.begin()
        self.assertEqual(self.do("ready", REV=rev), "four sets, shut\n")
        self.assertEqual(shell(c, "ready"), "REFUSED. Which commit?")                        # an empty REV in the shell
        self.assertEqual(self.do("ready", REV="0" * 40), f"REFUSED. STOP, claim nothing. {'0' * 40} is no commit")
        path, vault = self.root / "plant/jobs/claim-r8-tryfive.jsonl", sets.home() / "tryseven.once"
        kept = path.read_text()
        path.write_text(kept[:-9])
        broken = self.commit("a list that is not the one of the plan")
        path.write_text(kept)
        self.commit("and back")
        self.assertEqual(self.do("ready", REV=broken), f"REFUSED. STOP, claim nothing. plant/jobs/claim-r8-tryfive.jsonl in {broken[:9]} is not the list of this plan")
        index = self.index.read_text()                                                      # the draw broke off behind the file of the last set and before its line in the index
        self.index.write_text(json.dumps({k: v for k, v in json.loads(index).items() if k != "tryseven"}))
        cut = self.commit("a draw that broke off")
        self.assertEqual(self.do("ready", REV=cut), f"REFUSED. STOP, claim nothing. tryseven is not drawn in {cut[:9]}, and its file is there although the index of this checkout does not name it: see step 1")
        self.index.write_text(index)
        self.commit("and back")
        self.assertEqual(self.do("ready", REV=cut), f"REFUSED. STOP, claim nothing. tryseven is not drawn in {cut[:9]}")      # another index names that file: nobody may delete it
        self.assertEqual(self.do("ready", REV=rev), "four sets, shut\n")
        for file, why in ((path, "plant/jobs/claim-r8-tryfive.jsonl is not the list of this plan"), (vault, "tryseven.once is not there, or is not the frozen set")):
            kept, mode = file.read_bytes(), file.stat().st_mode
            file.chmod(0o600)
            file.write_bytes(kept[:-9])
            self.assertEqual(self.do("ready", REV=rev), f"REFUSED. STOP, claim nothing. {why}")
            file.write_bytes(kept)
            file.chmod(mode)
        (self.root / "plant/claim8.json").write_text("1\n")
        self.commit("the plan after the draw")
        self.assertEqual(self.do("ready", REV=rev), f"REFUSED. STOP, claim nothing. plant/claim8.json is not that of {rev[:9]}")
        self.git("rm", "-q", "plant/claim8.json")
        self.commit("and back")
        self.assertEqual(sets.claims(), {})                                                 # it opened none of them
        folder.mkdir()
        self.do("claim", "once06", REV=rev, FOLDER=folder)
        self.assertEqual(self.do("ready", REV=rev), "REFUSED. STOP, claim nothing. trysix has been opened for a claim")

    def test_a_list_that_is_held(self):
        """Its first five jobs fail, so the retry that lets it go is the first try of all others. Every job gets its two, the reader reads, and a third one changes nothing."""
        rev, folder, out = self.begin()
        folder.mkdir()
        db, new = self.claim_and_submit(rev, folder), c.SIDES["candidate"]["camera"]["planner"]
        with mock.patch.object(store, "kept", lambda folder: [dict(delivered_with_touch=True)]):        # the runs that a failed job had finished
            self.work(db, lambda p: "error" if p["set"] == "trysix" else "done")
        self.assertIn("python -m simq results trysix-r8", self.do("wait", "once06"))         # what the queue advises
        self.assertIn("delivered_with_touch", shell(simq, "results", "trysix-r8"))           # and what that would show
        said = self.do("errors", "once06")
        self.assertIn("trysix 0, round6: error. made up\ntrysix 0, candidate: error. made up\n", said)
        self.assertTrue(said.endswith("trysix-r8: 5 jobs without a result, 5 of them after one try only; 25 jobs have not finished; it is HELD, and only a retry lets the others start\n"
                                      "Retry it, when nothing of it runs any more: python -m simq retry trysix-r8\n"), said)
        self.assertNotIn("delivered", said)
        self.assertEqual(self.do("errors", "once04"), "tryfour-r8: 0 jobs without a result\nNo retry is needed\n")
        self.assertEqual(self.do("retry", "once06"), "5 requeued\n")
        self.work(db, lambda p: "timeout" if p["index"] == 9 or p["index"] == 0 and p["planner"] == new else "done")
        said = self.do("errors", "once06")
        self.assertIn("trysix 0, candidate: error, then timeout. made up\ntrysix 9, round6: timeout. made up\n", said)
        self.assertIn("trysix-r8: 3 jobs without a result, 2 of them after one try only\nRetry it", said)
        self.assertIn("REFUSED. 2 jobs left no result, the first: timeout", self.do("read", FILE=out))
        self.assertEqual(self.do("retry", "once06"), "3 requeued\n")
        self.work(db)
        self.assertEqual(self.do("errors", "once06"), "trysix-r8: 0 jobs without a result\nNo retry is needed\n")
        said, data = self.do("read", FILE=out), json.loads(out.read_text())
        self.assertIn("NO RESULT AFTER ONE RETRY, 1 jobs.", said)
        self.assertIn("camera candidate, trysix 0 (error, then timeout, then done)", said)    # it delivered at its third try, and that doesn't count
        self.assertEqual([(z["a"], z["b"]) for z in data["comparisons"]], [(36, 55)] * 4)
        self.assertEqual(shell(c, "errors", "trysix"), "REFUSED. No job of trysix has ended")
        self.assertEqual(shell(c, "errors"), "REFUSED. Of which batch?")

    def test_a_list_with_cancelled_jobs(self):
        rev, folder, out = self.begin()
        folder.mkdir()
        db = self.claim_and_submit(rev, folder)
        self.work(db, most=119)
        busy = db.execute("select batch from jobs where status='queued'").fetchone()[0]
        self.assertTrue(shell(c, "errors", busy).endswith(f"{busy}: 0 jobs without a result; 1 jobs have not finished\nWait until all have finished, and ask again\n"))
        self.assertEqual(shell(simq, "cancel", busy), "1 cancelled\n")
        self.assertEqual(shell(c, "errors", busy), f"{busy}: 0 jobs without a result; 1 jobs have not finished, 1 of them because somebody cancelled them\nRetry it, when nothing of it runs any more: python -m simq retry {busy}\n")
        self.assertIn("REFUSED. 1 jobs of", self.do("read", FILE=out))
        self.assertEqual(shell(simq, "retry", busy), "1 requeued\n")
        self.work(db)
        self.assertEqual(shell(c, "errors", busy), f"{busy}: 0 jobs without a result\nNo retry is needed\n")
        self.assertIn("PRIMARY, in the fixed order", self.do("read", FILE=out))

    def test_from_the_draw_to_the_development_sets(self):
        mine = tuple(self.NAMES.values())
        rev, folder, out = self.begin()
        self.assertEqual(self.do("ready", REV=rev), "four sets, shut\n")
        self.assertIn("lists, the folder of --out, is not there", self.do("claim", REV=rev, FOLDER=folder))
        self.assertEqual(sets.claims(), {})                                                 # and the set is still shut
        folder.mkdir()
        db = self.claim_and_submit(rev, folder)
        self.assertEqual({(b["timeout"], b["commit_sha"], b["entry"]) for b in db.execute("select * from batches")}, {(7200., rev, "score.run:one")})
        self.work(db, most=35)
        self.assertIn("REFUSED. 85 jobs of tryfour-r8, tryfive-r8, trysix-r8, tryseven-r8 are not finished", self.do("read", FILE=out))
        self.work(db, lambda p: "timeout" if (p["set"], p["index"]) in (("tryfive", 4), ("trysix", 14)) else "done")
        for name in self.NAMES:
            self.assertNotIn("delivered", self.do("wait", name))                            # it says how many have ended, and nothing of their results
        self.assertIn("REFUSED. 4 jobs left no result, the first: timeout", self.do("read", FILE=out))
        self.assertEqual([self.do("retry", name) for name in ("once05", "once06")], ["2 requeued\n"] * 2)
        self.work(db, lambda p: "error" if p["set"] == "tryfive" and p["planner"] == c.SIDES["candidate"]["camera"]["planner"] else "done")
        self.assertIn("REFUSED. The claim is about tryfour, tryfive, trysix and tryseven together, and these are runs of tryfour.", shell(c, "read", "tryfour-r8"))
        said, data = self.do("read", FILE=out), json.loads(out.read_text())
        self.assertIn("\n(1) firstbuild, delivered with touch, candidate 8 against the candidate of round 6: 36 -> 55 of 60, won 20, lost 1, p = ", said)
        self.assertEqual((data["stands"], [*data["claims"]], data["batches"]), ([1, 2, 3, 4], sorted(mine), [*c.BATCHES]))
        self.assertIn("NO RESULT AFTER ONE RETRY, 1 jobs.", said)
        self.assertIn("camera candidate, tryfive 4 (timeout, then error)", said)
        self.assertIn("Tried more than once, 3 jobs", said)
        self.assertNotIn("NO CLAIM", said)
        self.assertNotIn("this is a rerun", said)
        # it is read with the code of the claimed commit, and with the files that the text quotes
        for file in ("plant/claimed8.py", "plant/claim8.json"):
            (self.root / file).write_text("1\n")
            self.commit(f"{file} after the draw")
            self.assertIn(f"REFUSED. Not the code of the claimed commit {rev[:9]}: {file}. Read the claim in a checkout", self.do("read", FILE=out))
            self.git("rm", "-q", file)
            self.commit("and back")
        for name, other in self.NAMES.items():
            self.assertIn(f"{other} is a development set now: 15 requests", self.do("retire", name))
        self.commit("retired")
        self.assertIn("\nWhat stands: (1), (2), (3), (4)\n", self.do("read", FILE=out))         # and the claim can still be read


if __name__ == "__main__":
    unittest.main()
