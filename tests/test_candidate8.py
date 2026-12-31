"""The fourth candidate of package 3 (plant/candidate8.py): candidate 7 with the steps of round 8 that stayed, no other switch, its lists, and readers that name every loss and put the turned camera beside each
count. Made-up results, no physics, no planning."""
import contextlib
import io
import json
from pathlib import Path
import re
import tempfile
import unittest
from unittest import mock

import control
from plant import candidate7, candidate8 as c8, same7, trial7, trial8, unused
from robot.home_layout import FULL
from score import controllers, sets, verdict

plain = lambda x: json.loads(json.dumps(x))
WHAT = dict(ok=True, press=0., refusal=None, broke=None, cause="none", final="f", task="cup", familiar=True, end_s=20., think_s=5., steps={}, first="")
SIX = [*c8.CONDITIONS, *c8.TURNED.values()]
ORDERS = " ".join((Path(__file__).resolve().parents[1] / "CLAUDE.md").read_text().split())


def said(f, *a):
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        f(*a)
    return out.getvalue()


def counted(n, *conditions):
    """(won, lost, runs, [above 10 N before, after]) over these conditions of the counts of a trial."""
    some = [n[c] for c in conditions]
    return sum(len(x["won"]) for x in some), sum(len(x["lost"]) for x in some), sum(x["of"] for x in some), [sum(x["above_10N"][i] for x in some) for i in (0, 1)]


class What(unittest.TestCase):
    def test_candidate_7_with_the_steps_that_stayed_and_nothing_else(self):
        self.assertEqual(plain(c8.ARMS["r8"]), plain(trial8.arm(trial8.kept())))
        self.assertEqual([*c8.NEW], trial8.kept())
        self.assertEqual({*c8.STEPS}, {*candidate7.STEPS, *c8.NEW})
        self.assertEqual({*c8.OUT}, {*trial8.STEPS} - {*c8.NEW})
        self.assertEqual(plain(c8.ARMS["r6"]), plain(candidate7.ARMS["r6"]))
        self.assertEqual((candidate7.OPTIONS["centre"], "sight" in candidate7.OPTIONS, candidate7.PLANNER["camera"]["edge"]), (dict(share=.03), False, True))        # and candidate 7 stays as it was
        self.assertEqual({*c8.PLANNER}, {"camera"})
        self.assertFalse(verdict.study(dict(options=dict(c8.OPTIONS, planner=c8.PLANNER["camera"]))))
        for task in FULL:                                                           # a shelf keeps edge and gets no look, all others the other way round, and what is for bins is for bins
            on = {k: bool(control.chosen(v, task)) for k, v in dict(sight=c8.OPTIONS["sight"], edge=c8.PLANNER["camera"]["edge"], pace=c8.PLANNER["camera"]["pace"]).items()}
            self.assertEqual(on, dict(sight=task != "shelf", edge=task == "shelf", pace=task == "bin"), task)

    def test_every_sentence_has_the_counts_of_its_trial(self):
        for step, text in c8.NEW.items():
            z = trial8.known(step)
            won, lost, runs, press = counted(z["counts"], *c8.CONDITIONS)
            self.assertEqual((z["kept"], z["state"]), (True, "stays"))
            self.assertRegex(text, rf"It acts on {z['acts']} of the {z['looked']} fresh ", step)
            self.assertRegex(text, rf"{won} runs won and {lost} lost of {runs}, above 10 N {press[0]} to {press[1]}", step)
            won, lost, runs, press = counted(z["counts"], *c8.TURNED.values())
            self.assertIn(f"with the turned camera {won} won and {lost} lost of {runs}, above 10 N {press[0]} to {press[1]}.", text)
        self.assertIn("The third trial against pressing and no new idea", c8.NEW["bins"])
        near, nearer, both = (trial8.known(k) for k in ("near", "nearer", "both"))
        press = counted(near["counts"], *c8.CONDITIONS)[3]
        self.assertIn(f"from {press[0]} to {press[1]} of 80", c8.OUT["near"])
        _, _, runs, press = counted(near["counts"], *c8.TURNED.values())
        self.assertIn(f"with the turned camera from {press[0]} to {press[1]} of {runs}.", c8.OUT["near"])
        won, _, runs, press = counted(nearer["counts"], *c8.CONDITIONS)
        self.assertIn(f"Of the {won} runs of {runs} that it newly delivered {press[1]} press above 10 N, and {won // 5} were allowed", c8.OUT["nearer"])
        won, _, runs, press = counted(nearer["counts"], *c8.TURNED.values())
        self.assertIn(f"with the turned camera {press[1]} of the {won} runs of {runs}.", c8.OUT["nearer"])
        for z in (*(trial8.known(k) for k in c8.NEW), near):                        # and the sentences of the bar have the turned camera beside every count of presses
            press = counted(z["counts"], *c8.TURNED.values())[3]
            self.assertEqual([x.endswith(f"(turned camera {press[0]} to {press[1]})") for x in z["bar"] if "delivered runs above 10 N" in x], [True])
        self.assertIn(f"for {both['acts']} of the {both['looked']} fresh requests", c8.OUT["both"])
        self.assertEqual((near["kept"], nearer["kept"], both.get("kept", False)), (False, False, False))

    def test_what_it_takes_for_true_is_said(self):
        text = said(c8.say)
        for x in ("Simulated", "22 N", "dishes with 11", "cartons with 20", "nothing can break", "no claim", "option sight", "switch edge", "switch reread", "black or glossy", "turned camera", "29 forms", "third trial"):
            self.assertIn(x, text)
        for x in ("switch nearer", "setting near", "switch beside"):               # what is out takes nothing
            self.assertNotIn(x, text)
        for x in ("up to 0.30 m farther in is free", "drive was not simulated", "a shelf board level behind its front edge"):
            self.assertIn(x, " ".join(c8.__doc__.split()))
        n = json.loads((unused.OUT / "strange.json").read_text())["counts"]
        moved, turned = ([n[f"{c} {arm}"]["delivered"] for arm in ("c7", "sight", "gloss", "bulk")] for c in ("firstbuild", "firstbuild-turned"))
        self.assertIn("candidate 7 delivers {}, sight {}, with 70% of the points on the hands lost {}, with a model 2 mm larger than the hand {}; turned camera {}, {}, {} and {}.".format(*moved, *turned), " ".join(c8.__doc__.split()))
        self.assertIn(f"Tried on {n['firstbuild c7']['of'][0]} used requests", c8.__doc__)


class Lists(unittest.TestCase):
    def test_the_thirty_follow_the_rule_and_were_all_used(self):
        run = c8.noted()["joint"]["run"]
        self.assertEqual(run, c8.draw())
        cases, used = sets.read("fresh7")["cases"], unused.run()
        self.assertEqual([cases[i]["task"] for _, i in run], [t for t in FULL for _ in range(2)])
        self.assertTrue({tuple(k) for k in run} <= used.keys())
        self.assertFalse({tuple(k) for k in run} & {tuple(k) for k in trial8.known("nearer")["run"]})
        by = {cases[i]["task"]: used["fresh7", i] for _, i in run if cases[i]["cell"] not in sets.FAMILIAR}
        self.assertEqual({t: by[t] for t in ("scrubber", "palmbrush", "handoff", "bin")}, dict(scrubber="loft", palmbrush="dry", handoff="carton", bin="r8 bins"))        # where sight meets another step

    def test_every_list_is_what_it_says(self):
        keys = lambda jobs: [(p["set"], p["index"]) for p in jobs]
        joint, drawn, full, turned = c8.joint(), c8.drawn(), c8.full(), c8.turned()
        self.assertEqual([len(x) for x in (joint, drawn, full, turned, {*keys(full)})], [60, 60, 600, 600, 600])
        self.assertEqual(keys(full), keys(turned))
        self.assertEqual({p["set"] for p in full}, {"dev150", "once01", "once02", "once03"})
        for jobs, conditions in ((joint, SIX), (full, ["none", "mid", "firstbuild", "firstbuild-high"]), (turned, ["firstbuild-turned", "mid-turned"]), (drawn, ["none", "firstbuild", "firstbuild-turned"])):
            for p in jobs:
                self.assertEqual((p["conditions"], p["controller"], p["contacts"], "claim" in p, "study" in p), (conditions, "camera", "all", False, False))
        old = [p for p in candidate7.drawn("r6") if p["set"] == "dev150"]
        rest = lambda jobs: [{k: v for k, v in p.items() if k not in ("options", "planner", "conditions")} for p in jobs]
        self.assertEqual(rest(drawn), rest(old))                                    # the very requests and robot of the stored lists
        self.assertTrue(all({k: p[k] for k in ("options", "planner")} == c8.ARMS["r8"] for p in drawn + full + turned))


class Record(unittest.TestCase):
    def test_which_step_had_a_hand_in_a_run(self):
        r = lambda task="cup", executed=True, **m: dict(request=dict(task=task), executed=executed, metrics=m)
        look = lambda *used: dict(controller=dict(sight=dict(looks=[dict(used=x) for x in used])))
        for x, want in ((r(), {}), (r(**look(False, True)), dict(sight=True)), (r(**look(False, False)), dict(sight=False)), (r(**look()), {}), (r("bin"), dict(bins=True)), (r("bin", False), {}),
                        (r("bin", **look(True)), dict(sight=True, bins=True)), (r("handoff", force=dict(on=True, was=12., now=20.), **look(True)), dict(carton=True, sight=True)), (r("sink", nearer=dict(on=True)), dict(nearer=True))):
            self.assertEqual(c8.acted(x), want)


class Read(unittest.TestCase):
    """Sides that nobody ran: every run is delivered unless ``change`` says something else."""

    def lines(self, jobs, change=lambda p, c: None, status=lambda p: "done", tries=1):
        out = []
        for p in plain(jobs):
            s = status(p)
            out.append((p, s, tries, "c" * 40, {c: dict(WHAT, **(change(p, c) or {})) for c in p["conditions"]} if s == "done" else {}))
        return out

    def read(self, lines, *given, **patched):
        with mock.patch.object(c8, "lines", lambda batch: lines[batch] if isinstance(lines, dict) else lines), mock.patch.multiple(c8, NAME=c8.NAME, **patched):
            return said(c8.read, *given)

    def joint(self, change=lambda p, c: None, earlier=({}, {}, {}), **more):
        return self.read(self.lines(c8.joint(), change, **more), "joint", "x", earlier=lambda: earlier)

    def test_the_joint_trial_names_what_is_lost_and_which_steps_disturb_each_other(self):
        new = lambda p: "sight" in p["options"]
        brush = c8.noted()["joint"]["run"][-1]
        alone = {(*brush, c): dict(dry=dict(WHAT)) for c in c8.CONDITIONS}
        def change(some):
            return lambda p, c: dict(task="palmbrush", steps=dict(dry=True, sight=True), **(dict(ok=False, cause="carrying", first="3.0 s not held as planned", final="g") if c in some else {})) if new(p) and [p["set"], p["index"]] == brush else None
        text = self.joint(change(["mid"]), ({}, {}, alone))
        self.assertIn(f"LOST palmbrush fresh7 {brush[1]}, dry acts, sight acts. Now: carrying, 3.0 s not held as planned", text)
        self.assertIn("mid: with touch 30 -> 29 (turned camera 30 -> 30) of 30", text)
        self.assertIn(f"dry 1: {brush[1]} mid. THE STEPS do not disturb each other by the rule", text)
        self.assertIn("USED requests", text)
        text = self.joint(change(["mid", "firstbuild-turned"]), ({}, {}, alone))
        self.assertIn("lost against round 6: 2 of 180 runs, six conditions", text)
        self.assertIn("THE STEPS DISTURB EACH OTHER: the lists of the gate wait", text)
        self.assertIn("firstbuild-turned: with touch 30 -> 29 of 30", text)

    def test_the_joint_trial_compares_with_what_ran_before_and_with_the_other_camera(self):
        new = lambda p: "sight" in p["options"]
        first, second = (tuple(k) for k in c8.noted()["joint"]["run"][:2])
        text = self.joint(lambda p, c: dict(final="g") if new(p) and p["index"] == first[1] and c == "none" else None, ({(*k, c): dict(WHAT) for k in (first, second) for c in c8.CONDITIONS}, {}, {}))
        self.assertIn(f"where the same arm has run before, 8 runs: 7 end in the same state; NOT cup {first[1]} none, delivered True -> True", text)
        self.assertIn(f"FAULT: cup fresh7 {first[1]} none differs, and no step acted", text)
        self.assertIn("round 6 ends in the same state under both cameras in 60 of 60 pairs of runs", text)
        text = self.joint(lambda p, c: dict(final="h") if not new(p) and p["index"] == first[1] and c == "mid-turned" else None)
        self.assertIn(f"in 59 of 60 pairs of runs; not cup {first[1]} mid", text)
        text = self.joint(earlier=({}, {(*first, c): dict(WHAT, ok=c != "firstbuild", cause="carrying") for c in c8.CONDITIONS}, {}))
        self.assertIn("candidate 7 -> this candidate, 1 requests", text)
        self.assertIn(f"won  cup fresh7 {first[1]}, no step acts. Candidate 7: carrying", text)
        self.assertIn("firstbuild-turned: with touch 0 -> 1 of 1", text)

    def test_a_job_without_a_result_counts_against_the_candidate_after_its_second_try(self):
        new = lambda p: "sight" in p["options"]
        first = c8.joint()[0]["index"]
        for side, want in ((True, "none: with touch 30 -> 29 of 30"), (False, "none: with touch 30 -> 30 of 30")):
            lost = lambda p: "timeout" if new(p) is side and p["index"] == first else "done"
            with self.assertRaisesRegex(ValueError, "no result after one try: fresh7 .*simq retry x"):
                self.joint(status=lost)
            text = self.joint(status=lost, tries=2)
            self.assertIn(want, text)
            self.assertIn(f"counted against this candidate: {'r8' if side else 'r6'} fresh7 {first} (timeout)", text)

    def gate(self, change=lambda i, c: None, bars=51, tilt=51, cut=None, **more):
        """A gate of 60 requests of dev150: round 6 refuses the first ten and presses on request 20."""
        both = c8.full()[:60], c8.turned()[:60]
        old = {(p["set"], p["index"], c): dict(WHAT, ok=p["index"] >= 10, press=12. if p["index"] == 20 else 0., cause="refusing", refusal=None if p["index"] >= 10 else "no_path") for p in both[0] for c in p["conditions"]}
        known = {**old, **c8.copied(old)}
        lines = {k: self.lines(x, lambda p, c: dict(known[p["set"], p["index"], c], **(change(p["index"], c) or {}))) for k, x in zip("xy", both)}
        if cut:
            lines[cut] = lines[cut][:-1]
        more = dict(dict(full=lambda: both[0], turned=lambda: both[1], WAS=dict.fromkeys(c8.CONDITIONS, 50), PRESSED=dict(zip(c8.GROUPS, (0, 4))), TURNED_BAR=tilt), **more)
        with mock.patch.multiple(candidate7, stored=lambda: old, BARS=dict.fromkeys(c8.CONDITIONS, bars), PRESSED=more["PRESSED"]):
            return self.read(lines, "gate", "x", "y", **more)

    def test_the_gate(self):
        won = lambda i, c: dict(ok=True, refusal=None, steps=dict(spoon=True, sight=True), task="spoon", final="g") if i == 4 else None
        text = self.gate(won)
        self.assertIn("ALL BARS MET", text)
        self.assertIn("without the 1 requests on which reread or nearer acted (dev150 4; nearer is not in this candidate), round 6 -> this candidate, 59 requests\nnone: with touch 50 -> 50 of 59", text)
        self.assertIn("won  spoon dev150 4, spoon acts, sight acts. Round 6: no_path", text)
        self.assertIn("firstbuild: with touch 50 -> 51 (turned camera 50 -> 51) of 60", text)
        self.assertIn("no claim", text)
        self.assertIn("firstbuild-turned: 51 of 60 with touch, at least 51 asked for, round 6 had 50", text)
        for word in ("dev150, round 6", "once03, round 6", "once02 and once03, round 6", "dev150 and once01, round 6"):       # by set and by the groups of the bars
            self.assertIn(word, text)
        self.assertIn("over the four conditions, 240 runs: no press above 10 N 196 -> 200, delivered above 10 N 4 -> 4; turned camera, two conditions, delivered above 10 N 2 -> 2", text)

    def test_the_gate_is_missed_with_either_camera_or_by_presses_and_names_who_is_lost(self):
        won = lambda i, c: dict(ok=True, refusal=None, steps=dict(sight=True), final="g") if i == 4 else None
        text = self.gate(lambda i, c: won(i, c) if c != "firstbuild-turned" else None)
        self.assertIn("MISSED firstbuild-turned: 50 of 60 with touch, at least 51 asked for, round 6 had 50", text)
        self.assertIn("met    firstbuild: 51 of 60", text)
        self.assertIn("THE GATE IS NOT PASSED", text)
        text = self.gate(lambda i, c: won(i, c) or (dict(press=11., steps=dict(carton=True)) if i == 30 and c == "mid" else dict(ok=False, cause="carrying", first="4.0 s hand on object", steps=dict(sight=True)) if (i, c) == (33, "none") else None))
        self.assertIn("MISSED dev150 and once01: 5 delivered runs above 10 N of 240, at most 4 allowed, round 6 had 4", text)
        self.assertIn("MISSED none: 50 of 60 with touch, at least 51 asked for", text)
        self.assertIn("LOST cup dev150 33, sight acts. Now: carrying, 4.0 s hand on object", text)

    def test_an_unfinished_list_is_refused_whichever_it_is(self):
        for cut in "xy":
            with self.assertRaisesRegex(ValueError, f"{cut} is not finished: 1 of 60"):
                self.gate(cut=cut)
        with self.assertRaisesRegex(ValueError, "stored rows of round 6"):
            self.gate(WAS=dict(dict.fromkeys(c8.CONDITIONS, 50), mid=49))
        jobs = self.lines(c8.joint())
        for some, why in ((jobs + self.lines(c8.full()[:1]), "not in this list"), ([(*jobs[0][:3], "d" * 40, jobs[0][4]), *jobs[1:]], "more than one commit")):
            with self.assertRaisesRegex(ValueError, why):
                self.read(some, "joint", "x")

    def test_both_lists_of_the_gate_come_from_one_commit(self):
        real = c8.results
        def other(batch, want, ran=None):
            out = real(batch, want, ran)
            ran.add("d" * 40 if batch == "y" else "c" * 40)
            return out
        with mock.patch.object(c8, "results", other), self.assertRaisesRegex(ValueError, "x and y ran from two commits: c+, d+"):
            self.gate()

    def test_a_run_without_the_check_of_its_frames_is_not_read(self):
        """From the file of results on, as the lead reads a list."""
        from simq import store
        p = plain(c8.job("r8", "dev150", 0, ("none",)))
        run = dict(condition=dict(name="none"), request=dict(task="cup", familiar=True), executed=True, delivered_with_touch=True, refusal=None, cause="", hashes={}, options={}, metrics=dict(frames=dict(planned=1, exposed=[3.], given=1), sight=[{}]))
        good = dict(job="1", params=p, status="done", commit="c", entry="score.run:one", record=dict(runs=[run]))
        drawn = dict(good, params=dict(p, wrist={}), entry="bodies.trial:one")
        bare = dict(good, record=dict(runs=[dict(run, metrics={})]))
        with tempfile.TemporaryDirectory() as d, mock.patch.object(store, "HOME", Path(d)):
            (Path(d) / "results").mkdir()
            for name, x in dict(good=good, drawn=drawn, bare=bare, odd=dict(drawn, entry="score.run:one"), lost=dict(good, status="timeout", record=None)).items():
                (Path(d) / "results" / f"{name}.jsonl").write_text(json.dumps(x) + "\n")
            self.assertEqual([len(c8.lines(k)) for k in ("good", "drawn", "lost")], [1, 1, 1])
            for name, why in (("bare", "no check of its frames"), ("odd", "not as bodies.trial:one")):
                with self.assertRaisesRegex(ValueError, why):
                    c8.lines(name)

    def test_the_robot_as_drawn(self):
        stored = {f"p3l-drawn-{k}": self.lines(candidate7.drawn(k), lambda p, c: dict(ok=False, cause="gripping") if k == "r6" and p["index"] == 5 and p["set"] == "dev150" else None) for k in ("r6", "r7")}
        with mock.patch.object(candidate7, "lines", stored.get):
            text = self.read(self.lines(c8.drawn(), lambda p, c: dict(ok=False, final="g", steps=dict(sight=True), cause="carrying") if (p["index"], c) == (19, "firstbuild-turned") else None), "drawn", "x")
        for x in ("RAN ON THE ROBOT AS DRAWN", "LEFT OUT of the runs with the drawn wrist", "robot as drawn, dev150, round 6 -> this candidate, 60 requests\nnone: with touch 59 -> 60 of 60", "robot as drawn, dev150, candidate 7 -> this candidate, 60 requests",
                  "firstbuild-turned: with touch 60 -> 59 of 60", "LOST cup dev150 19, sight acts. Now: carrying"):
            self.assertIn(x, text)

    def test_the_counts_are_written_beside_the_draw(self):
        with tempfile.TemporaryDirectory() as d:
            file = Path(d) / "candidate8.json"
            file.write_text(json.dumps(dict(joint=c8.noted()["joint"])))
            with mock.patch.object(unused, "OUT", Path(d)):
                self.read(self.lines(c8.joint()), "joint", "x", "write", FILE=file, earlier=lambda: ({}, {}, {}))
            z = json.loads(file.read_text())["joint"]
            self.assertEqual((z["run"], z["batch"], z["counts"]["mid"]["touch"], z["counts"]["mid-turned"]["touch"], z["pairs"]), (c8.noted()["joint"]["run"], "x", [30, 30], [30, 30], {}))

    def test_the_bars_are_those_of_the_orders(self):
        n = dict(re.findall(r"(firstbuild-high|firstbuild|mid|none) at least (\d+)", ORDERS.split("**Bars of the full list**")[1].split("It is a gate")[0]))
        self.assertEqual({k: int(v) for k, v in n.items()}, c8.BARS)
        self.assertIn("at most 93 of 1,200 on once02 and once03 and at most 110 of 1,200 on dev150 and once01", ORDERS)
        self.assertEqual([*c8.PRESSED.items()], [(("once02", "once03"), 93), (("dev150", "once01"), 110)])
        self.assertIn(f"the gate asks for {c8.TURNED_BAR} of 600 with both", ORDERS)
        self.assertEqual(same7.SETS, c8.SETS)


if __name__ == "__main__":
    unittest.main()
