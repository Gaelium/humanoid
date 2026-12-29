"""The third candidate of package 3 (plant/candidate7.py): round 6 with the steps that stayed, no other switch, its lists, and readers that name every loss. Made-up results, no physics, no planning."""
import contextlib
import io
import json
from pathlib import Path
import re
import tempfile
import unittest
from unittest import mock

import numpy as np

from plant import candidate, candidate6, candidate7 as c7, trial7
from robot.home_layout import FULL
from score import controllers, sets

plain = lambda x: json.loads(json.dumps(x))
WHAT = dict(ok=True, press=0., refusal=None, broke=None, cause="none", final="f", task="cup", familiar=True, end_s=20., think_s=5., steps={}, first="")


def said(f, *a):
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        f(*a)
    return out.getvalue()


class What(unittest.TestCase):
    def test_round_6_with_the_steps_that_stayed_and_nothing_else(self):
        self.assertEqual(plain(c7.ARMS["r7"]), plain(trial7.arm(trial7.kept())))
        self.assertEqual({*c7.STEPS}, {*trial7.kept()})
        self.assertEqual(plain(c7.ARMS["r6"]), plain(dict(options=candidate.OPTIONS, planner=candidate6.PLANNER["camera"])))
        self.assertEqual((c7.PLANNER["camera"]["force"], candidate6.PLANNER["camera"]["force"], candidate.OPTIONS["centre"]), (dict(box=20), True, True))         # and round 6 itself stays as it was
        self.assertEqual({*c7.PLANNER["camera"]} - {*candidate6.PLANNER["camera"]}, {"dry", "loft", "deeper", "reread", "handle"})
        self.assertEqual({*c7.PLANNER}, {"camera"})

    def test_every_sentence_has_the_counts_of_its_trial(self):
        for step, text in c7.STEPS.items():
            z = trial7.known(step)
            n = z.get("counts", {}).values()
            won, lost, runs = (sum(map(f, n)) for f in (lambda x: len(x["won"]), lambda x: len(x["lost"]), lambda x: x["of"]))
            self.assertEqual(text.startswith("NOT SHOWN"), z["state"] == "not shown", step)
            self.assertRegex(text, rf"It acts on {z['acts']} of the {z['looked']} fresh ", step)
            self.assertRegex(text, rf"{won} runs won and {lost} lost of {runs}\b", step)
            self.assertEqual((z["kept"], z["state"] != "out"), (True, True))
        press = [sum(x["above_10N"][i] for x in trial7.known("carton")["counts"].values()) for i in (0, 1)]
        self.assertIn(f"above 10 N {press[0]} to {press[1]}", c7.STEPS["carton"])
        for step in ("press", "press2", "beside", "far", "near", "over", "both", "shelf"):
            self.assertFalse(trial7.known(step)["kept"], step)
            self.assertIn(step, c7.__doc__.split("Out of round 7:")[1])
        needs = {k: trial7.STEPS[k]["needs"] for k in ("far", "near", "over", "both", "shelf")}         # why these were not tried: what each of them stands on, not how hard it presses
        self.assertEqual(needs, dict(far=["press2"], both=["press2"], shelf=["press2"], near=["far"], over=["far"]))
        self.assertIn("far, both and shelf need press or press2, near and over need far", c7.__doc__)

    def test_what_loft_changed_is_said_as_it_was(self):
        """The sentence said "holds a scrubber 6 mm higher", and none of the six is held 6 mm higher than without the step. A separate reader found it."""
        z = trial7.known("loft")
        holds = {(s, i): (old, low, new, high) for s, i, old, low, new, high in z["holds"]["first"]}
        self.assertEqual({*holds}, {tuple(k) for k in z["run"]})
        self.assertEqual({x[0] for x in holds.values()}, {"side64"})                                   # a level hand before
        changed = {k: x for k, x in holds.items() if x[0] != x[2]}
        inclined = {k for k, x in changed.items() if x[2].startswith("p0.80")}                          # .80 rad
        self.assertLess(max(abs(holds[k][3] - holds[k][1]) for k in inclined), 1.)
        self.assertLess(max(x[3] - x[1] for x in holds.values()), 6.)
        won = [tuple(k) for n in z["counts"].values() for k in n["won"]]
        self.assertIn(f"{len(inclined)} of the {len(changed)} changed plans", c7.STEPS["loft"])
        self.assertIn(f"inclined by {np.degrees(.8):.0f} degrees", c7.STEPS["loft"])
        self.assertIn(f"{sum(k in inclined for k in won)} of the {len(won)} wins are theirs", c7.STEPS["loft"])
        for n in (z["counts"], z["again"]["counts"]):                                                  # with the hands too high: score/controllers.py says so beside every number
            high = n["firstbuild-high"]
            self.assertEqual((high["of"], len(high["won"]), len(high["lost"])), (6, 1, 0))
        self.assertIn("on 6 fresh requests it won one run there and lost none", controllers.ASSUMES["loft"])

    def test_what_it_takes_for_true_is_said(self):
        text = said(c7.say)
        for x in ("Simulated", "22 N", "cartons with 20", "nothing can break", "no claim", "switch reread", "switch dry", "switch deeper", "switch loft", "switch handle", "setting box", "setting share", "switch tops"):
            self.assertIn(x, text)
        for x in ("setting near", "switch beside", "setting far", "setting level"):         # what is out takes nothing
            self.assertNotIn(x, text)


class Lists(unittest.TestCase):
    def test_the_thirty_follow_the_rule_and_no_trial_has_run_them(self):
        run = c7.noted()["joint"]["run"]
        self.assertEqual(run, c7.draw())
        cases = sets.read("fresh7")["cases"]
        self.assertEqual([cases[i]["task"] for _, i in run], [t for t in FULL for _ in range(2)])
        gone = {tuple(x) for k in trial7.STEPS for x in trial7.known(k).get("run", ())}
        self.assertFalse({tuple(x) for x in run} & gone)
        for t in FULL:
            left = {c["cell"] in sets.FAMILIAR for i, c in enumerate(cases) if c["task"] == t and ("fresh7", i) not in gone}
            self.assertEqual({cases[i]["cell"] in sets.FAMILIAR for _, i in run if cases[i]["task"] == t}, left, t)

    def test_every_list_is_what_it_says(self):
        keys = lambda jobs: [(p["set"], p["index"]) for p in jobs]
        joint, together, full = c7.joint(), c7.together(), c7.full()
        self.assertEqual((len(joint), len(together), len(full), len({*keys(full)})), (60, 40, 600, 600))
        self.assertEqual({p["set"] for p in full}, {"dev150", "once01", "once02", "once03"})
        self.assertEqual({*keys(together)}, {tuple(k) for s in c7.STEPS for k in trial7.known(s)["run"]})
        for p in joint + together + full:
            self.assertEqual((p["conditions"], p["controller"], p["contacts"], "claim" in p, "study" in p), (["none", "mid", "firstbuild", "firstbuild-high"], "camera", "all", False, False))
        six, seven = c7.drawn("r6"), c7.drawn("r7")
        from bodies import DESIGNS, trial
        common = [p for p in trial.design(60) if p["controller"] == "camera"] + [p for p in trial.fresh("design") if p["controller"] == "camera"]
        rest = lambda jobs: [{k: v for k, v in p.items() if k not in ("options", "planner")} for p in jobs]
        self.assertEqual((len(six), rest(six), rest(seven)), (90, rest(common), rest(common)))          # the very requests, conditions and robot of the lists of round 4
        self.assertTrue(all({k: p[k] for k in DESIGNS["drawn"]} == DESIGNS["drawn"] for p in seven))
        self.assertEqual([{k: p[k] for k in ("options", "planner")} for p in (six[0], seven[0])], [*c7.ARMS.values()])


class Record(unittest.TestCase):
    def test_which_step_had_a_hand_in_a_run(self):
        r = lambda task="cup", executed=True, **m: dict(request=dict(task=task), executed=executed, metrics=m)
        for x, want in ((r(), {}), (r("palmbrush", dry=dict(on=True, think_s=2.)), dict(dry=True)), (r("palmbrush", dry=dict(on=False, think_s=2.)), dict(dry=False)), (r("palmbrush", dry=dict(on=False, over_mm=20.)), {}),
                        (r("scrubber", loft=dict(on=True, think_s=2.)), dict(loft=True)), (r("handoff", force=dict(on=True, was=12., now=20.)), dict(carton=True)), (r("handoff", force=dict(on=False, why="", was=12.)), {}),
                        (r("cup", force=dict(on=True, was=9., now=22.), deeper=None), {}), (r("cup", deeper=24.), dict(deeper=True)), (r("spoon", reread=dict(why="x")), dict(spoon=True)), (r("shelf", False, reread=dict(why="x")), dict(spoon=False))):
            self.assertEqual(c7.acted(x), want)


class Read(unittest.TestCase):
    """Two sides that nobody ran: every run is delivered unless ``change`` says something else."""

    def lines(self, jobs, change=lambda p, c: None, status=lambda p: "done", tries=1):
        out = []
        for p in plain(jobs):
            s = status(p)
            out.append((p, s, tries, "c" * 40, {c: dict(WHAT, **(change(p, c) or {})) for c in p["conditions"]} if s == "done" else {}))
        return out

    def read(self, lines, *given, **patched):
        with mock.patch.object(c7, "lines", lambda batch: lines[batch] if isinstance(lines, dict) else lines), mock.patch.multiple(c7, NAME=c7.NAME, **patched):
            return said(c7.read, *given)

    def test_a_step_that_loses_two_runs_goes_out_and_a_change_without_a_step_is_a_fault(self):
        new = lambda p: "dry" in p["planner"]
        a, b, other = c7.noted()["joint"]["run"][20], c7.noted()["joint"]["run"][21], c7.noted()["joint"]["run"][0]
        def change(p, c, conditions):
            if [p["set"], p["index"]] in (a, b):
                return dict(task="handoff", steps=dict(carton=True) if new(p) else {}, **(dict(ok=False, cause="carrying", first="3.0 s not held as planned", final="g") if new(p) and [p["set"], p["index"]] == a and c in conditions else {}))
        for conditions, out in ((("mid",), "no step"), (("mid", "firstbuild"), "carton")):
            text = self.read(self.lines(c7.joint(), lambda p, c: change(p, c, conditions)), "joint", "x")
            self.assertIn(f"to blame for two lost runs or more, and out: {out}", text)
            self.assertIn("LOST handoff fresh7 302, carton acts. Now: carrying, 3.0 s not held as planned", text)
            self.assertIn(f"carton: acts on 2 requests, 0 runs won and {len(conditions)} lost of 8", text)
            self.assertNotIn("FAULT", text)
        text = self.read(self.lines(c7.joint(), lambda p, c: dict(final="g") if new(p) and [p["set"], p["index"]] == other and c == "none" else None), "joint", "x")
        self.assertIn(f"FAULT: cup fresh7 {other[1]} none differs, and no step acted", text)

    def test_a_job_without_a_result_counts_against_the_candidate_after_its_second_try(self):
        new = lambda p: "dry" in p["planner"]
        first = c7.joint()[0]["index"]
        for side, want in ((True, "none: with touch 30 -> 29 of 30"), (False, "none: with touch 30 -> 30 of 30")):
            lost = lambda p: "timeout" if new(p) is side and p["index"] == first else "done"
            with self.assertRaisesRegex(ValueError, "no result after one try: fresh7 .*simq retry x"):
                self.read(self.lines(c7.joint(), status=lost), "joint", "x")
            text = self.read(self.lines(c7.joint(), status=lost, tries=2), "joint", "x")
            self.assertIn(want, text)
        jobs = self.lines(c7.joint())
        for some, why in ((jobs[:-1], "not finished: 1 of 60"), (jobs + self.lines(c7.full()[:1]), "not in this list"), ([(*jobs[0][:3], "d" * 40, jobs[0][4]), *jobs[1:]], "more than one commit")):
            with self.assertRaisesRegex(ValueError, why):
                self.read(some, "joint", "x")

    def test_the_gate(self):
        jobs = c7.full()[:60]
        old = {(p["set"], p["index"], c): dict(WHAT, ok=p["index"] >= 10, press=12. if p["index"] == 20 else 0., first="", cause="refusing", refusal=None if p["index"] >= 10 else "no_path") for p in jobs for c in p["conditions"]}
        was, near = dict.fromkeys(c7.CONDITIONS, 50), dict(zip(c7.GROUPS, (0, 4)))
        def run(change, bars=51):
            return self.read(self.lines(jobs, lambda p, c: dict(old[p["set"], p["index"], c], **(change(p["index"], c) or {}))), "full", "x", full=lambda: jobs, stored=lambda: old, WAS=was, PRESSED=near, BARS=dict.fromkeys(c7.CONDITIONS, bars))
        won = lambda i, c: dict(ok=True, refusal=None, steps=dict(spoon=True), task="spoon", final="g") if i == 4 else None
        text = run(won)
        self.assertIn("ALL BARS MET", text)
        self.assertIn("without the 1 requests on which reread acted (dev150 4), round 6 -> this candidate, 59 requests\nnone: with touch 50 -> 50 of 59", text)
        self.assertIn("won  spoon dev150 4, spoon acts. Round 6: no_path", text)
        self.assertIn("no claim", text)
        self.assertIn("refused before and planned now: 4 runs", text)
        text = run(won, 52)
        self.assertIn("MISSED firstbuild: 51 of 60 with touch, at least 52 asked for, round 6 had 50", text)
        self.assertIn("THE GATE IS NOT PASSED", text)
        text = run(lambda i, c: won(i, c) or (dict(press=11., steps=dict(carton=True)) if i == 30 and c == "mid" else None))
        self.assertIn("MISSED dev150 and once01: 5 delivered runs above 10 N of 240, at most 4 allowed, round 6 had 4", text)
        self.assertIn("mid: with touch 50 -> 51 of 60, no press above 10 N 49 -> 49, delivered above 10 N 1 -> 2", text)
        with self.assertRaisesRegex(ValueError, "stored rows of round 6"):
            self.read(self.lines(jobs), "full", "x", full=lambda: jobs, stored=lambda: old, WAS=dict(was, mid=49), PRESSED=near)

    def test_the_robot_as_drawn_and_the_steps_together(self):
        text = self.read(dict(six=self.lines(c7.drawn("r6")), seven=self.lines(c7.drawn("r7"), lambda p, c: dict(ok=False, final="g", steps=dict(loft=True), cause="gripping") if p["index"] == 6 and p["set"] == "dev150" else None)), "drawn", "six", "seven")
        self.assertIn("RAN ON THE ROBOT AS DRAWN", text)
        self.assertIn("LEFT OUT of the runs with the drawn wrist", text)
        self.assertNotIn("AS DRAWN", said(c7.say))
        self.assertIn("robot as drawn, dev150, round 6 -> this candidate, 60 requests\nnone: with touch 60 -> 59 of 60", text)
        self.assertIn("the 30 requests of bodies.trial fresh, round 6 -> this candidate, 30 requests\nfirstbuild: with touch 30 -> 30 of 30", text)
        stored = lambda step, batch: ({}, {(*k, c): dict(ok=True, press=0., refusal=None, path=["p", "f"], cause="none") for k in map(tuple, trial7.known(step)["run"]) for c in c7.CONDITIONS})
        with mock.patch.object(trial7, "rows", stored):
            self.assertIn("160 of 160 runs end exactly as in the trial of their step alone", self.read(self.lines(c7.together()), "together", "x"))
            text = self.read(self.lines(c7.together(), lambda p, c: dict(final="g", ok=False) if (p["index"], c) == (201, "mid") else None), "together", "x")
            self.assertRegex(text, "159 of 160 .*\n  dry: cup fresh7 201 mid differs, delivered True -> False")

    def test_the_counts_are_written_beside_the_draw(self):
        with tempfile.TemporaryDirectory() as d:
            file = Path(d) / "x.json"
            file.write_text(json.dumps(dict(joint=c7.noted()["joint"])))
            self.read(self.lines(c7.joint()), "joint", "x", "write", FILE=file)
            z = json.loads(file.read_text())["joint"]
            self.assertEqual((z["run"], z["batch"], z["counts"]["mid"]["touch"], z["out"]), (c7.noted()["joint"]["run"], "x", [30, 30], []))

    def test_the_bars_are_those_of_the_orders(self):
        orders = " ".join((Path(__file__).resolve().parents[1] / "CLAUDE.md").read_text().split())
        n = dict(re.findall(r"(firstbuild-high|firstbuild|mid|none) at least (\d+)", orders.split("**Bars of the full list**")[1].split("It is a gate")[0]))
        self.assertEqual({k: int(v) for k, v in n.items()}, c7.BARS)
        self.assertIn("at most 93 of 1,200 on once02 and once03 and at most 110 of 1,200 on dev150 and once01", orders)
        self.assertEqual([*c7.PRESSED.items()], [(("once02", "once03"), 93), (("dev150", "once01"), 110)])


if __name__ == "__main__":
    unittest.main()
