"""The tool of the one trial of the second form of sight (plant/trial9.py) and its plan. Made-up plans and results, no physics. Fresh requests are handled by their names alone: none is planned or looked at here."""
from collections import Counter
import contextlib
import copy
import dataclasses
import hashlib
import io
import json
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock

import numpy as np

import bodies
import control
from control import fitted, sight
from plant import attempts, candidate7, candidate8, trial8, trial9, unused
from score import controllers, verdict

BARS = """A, accuracy (the lead's). A hand counts as wrong if the correction in force as its jaws begin to close is more than 4.0 mm off, over all conditions of the list, turned camera included. Wrong hands with the new form are at most half of those with candidate 8, both robots together, and not more on either robot.
A, unequal ends (mine, harder). A hand that comes to the grip with candidate 8 but not with the new form counts as wrong for the new form. A hand that comes to the grip only with the new form counts with its own error, and as right for candidate 8.
A2 (mine, on top). Hands more than 8 mm off are not more than with candidate 8 on either robot. With the turned camera alone, hands more than 4 mm off are not more than with candidate 8 on either robot.
B, deliveries (the lead's). Delivered with touch, summed over the conditions, is not fewer than candidate 8 on the robot as drawn and not fewer on the simple robot. At none on the robot as drawn it is not fewer than candidate 7.
C, presses (the lead's). Delivered runs that press above 10 N, over all runs of both robots, are at most 2 more than with candidate 8.
D, before the draw (mine). Candidate 8 as it stands ends in the stored state in every compared run, with at least four hand-overs among them, and every run with sight carries the check of its frames. If not, no fresh request is planned."""
DECIDES = "All of A, A2, B and C have to hold. One missed bar means the form goes out. Printed beside them without a bar: the same counts at 3, 5, 6 and 8 mm, by condition and by task."
plain = lambda x: json.loads(json.dumps(x))
arms = lambda k: plain(trial9.ARMS[k])


class Plan(unittest.TestCase):
    def test_the_new_arm_is_candidate_8_and_one_setting(self):
        new, old = arms("second"), arms("r8")
        self.assertEqual(old, plain(dict(options=candidate8.OPTIONS, planner=candidate8.PLANNER["camera"])))
        self.assertEqual(arms("r7"), plain(dict(options=candidate7.OPTIONS, planner=candidate7.PLANNER["camera"])))
        self.assertEqual(new["options"]["sight"], trial9.PLAN["form"]["options"]["sight"])
        self.assertIs(new["options"]["sight"].pop("second"), True)
        self.assertEqual(new, old)
        self.assertNotIn("second", candidate8.OPTIONS["sight"])                      # and building it left candidate 8 alone
        self.assertFalse(sight.Settings().second)

    def test_shelves_get_no_look_and_keep_edge(self):
        for name in ("r8", "second"):
            for task in [*trial9.TASKS, "shelf"]:
                a = trial9.ARMS[name]
                self.assertEqual((trial8.looks(a, task), bool(control.chosen(a["planner"]["edge"], task))), (task != "shelf", task == "shelf"), (name, task))
        self.assertFalse(any(trial8.looks(trial9.ARMS["r7"], t) for t in trial9.TASKS))
        self.assertEqual((len(trial9.TASKS), "shelf" in trial9.TASKS), (14, False))

    def test_no_setting_was_tuned_again(self):
        self.assertEqual(plain(dataclasses.asdict(fitted.Settings())), trial9.PLAN["settings"])
        self.assertEqual(fitted.PLAY, trial9.PLAN["play"])
        s = sight.Settings()
        self.assertEqual((s.think, s.limit, s.tries, s.still, s.patience, attempts.LIMIT["sight"]), (2., 14., 3, .35, 1., 14.))       # no extra look, and no more time for them

    def test_the_bars_word_for_word(self):
        self.assertEqual("\n".join(x for some in trial9.PLAN["bars"].values() for x in some), BARS)
        self.assertEqual(trial9.PLAN["decides"], DECIDES)
        self.assertEqual((trial9.WRONG, trial9.FAR, trial9.MORE, trial9.HANDOVERS, trial9.LIMITS), (4., 8., 2, 4, (3., 4., 5., 6., 8.)))
        self.assertTrue(trial9.PLAN["expected"].startswith("Written on 31 December 2026, before any fresh request was planned"))

    def test_what_it_takes_for_true_is_said_with_this_form_alone(self):
        new = controllers.ASSUMES["fitted"]
        said = {k: controllers.assumes(dict(trial9.ARMS[k]["options"], planner=trial9.ARMS[k]["planner"]), "camera") for k in trial9.ARMS}
        self.assertEqual([k for k, v in said.items() if new in v], ["second"])
        self.assertEqual([x for x in said["second"] if x != new], said["r8"])
        self.assertEqual([x for x in trial9.supposed() if x.startswith("(the new form)")], [f"(the new form) {new}"])
        for x in ("behind the gears", "about the same in all joints", "shape of its model", "as rigid as in the simulator", "wheel odometry", "in part only"):
            self.assertIn(x, new)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            trial9.say()
        for x in ("Everything is simulated", "22 N", "11 N", "16 N", "20 N", "nothing can break", "turned camera", *trial9.PLAN["assumes"]):
            self.assertIn(x, out.getvalue())


class Fake(unittest.TestCase):
    """Folders of its own for what the tool writes, and results that nobody ran."""

    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.folder = Path(d.name)
        self.patch(mock.patch.object(unused, "NEXT", self.folder / "r9"))
        self.patch(mock.patch.object(unused, "LAST", self.folder / "r10"))                      # what round 10 has run counts as unused here

    def patch(self, p):
        p.start()
        self.addCleanup(p.stop)

    def open(self, **more):
        trial9.save("before", dict(dict(met=True, traced="somebody else"), **more))

    def given(self, **batches):
        self.patch(mock.patch("simq.store.results", lambda name: plain(batches[name])))

    def say(self, f, *a):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            f(*a)
        return out.getvalue()

    def planned(self, step=trial9.STEP, each=40, whole=600, refused=lambda k, robot: None, **more):
        """What plant.trial9:plans would give back"""
        task, out = trial9.pool(step), []
        for p in plain([*trial9.planning(step, each, whole)]):
            rows = [dict(set=n, index=i, task=task[n, i], cell="same", familiar=True, robots={r: dict(refusal=x) if (x := refused((n, i), r)) else dict(refusal=None, path=f"{r} {n} {i}", hands="ab" if task[n, i] in ("handoff", "bowl", "plate", "bin") else "a") for r in trial9.ROBOTS})
                    for n, i in p["requests"]]
            out.append(dict(dict(params=p, status="done", commit="c", record=dict(plans=rows)), **more))
        return out

    def chosen(self):
        self.open()
        self.given(plans=self.planned())
        self.say(trial9.choose, trial9.STEP, "plans")
        return trial9.known(trial9.STEP)


class Draw(Fake):
    def test_the_pool_and_its_order(self):
        order = [*trial9.pool("second")]
        free = {k for k, (task, _) in unused.left().items() if task != "shelf"}
        self.assertEqual({*order}, free)
        self.assertEqual((len(order), min(Counter(trial9.pool("second").values()).values())), (525, 19))
        self.assertEqual(order, sorted(order, key=lambda k: hashlib.sha256(f"round9|second|{k[0]}|{k[1]}".encode()).hexdigest()))
        self.assertEqual({k[0] for k in order} - {"fresh7", "homesthree", "homesfour", "homesfive"}, set())
        used = {tuple(k) for k in candidate8.noted()["joint"]["run"]}
        self.assertLessEqual({*trial9.pool("rehearsal")}, used)
        self.assertFalse({*trial9.pool("rehearsal")} & {*order})
        with self.assertRaises(ValueError):
            trial9.pool("third")

    def test_two_of_each_task_and_then_the_whole_order(self):
        every = trial9.pool("second")
        run, looked = trial9.walk("second", dict.fromkeys(every, True))
        self.assertEqual((len(run), len({*run}), looked), (40, 40, run))
        for n, t in enumerate(trial9.TASKS):
            self.assertEqual(run[2 * n:2 * n + 2], [k for k in every if every[k] == t][:2])
        self.assertEqual(run[28:], [k for k in every if k not in run[:28]][:12])
        self.assertEqual((run, looked), trial9.walk("second", dict.fromkeys(every, True)))      # the same again
        none = {run[0], run[28]}                                                                # who has no plan makes room for the next one, of its task or of all
        again, seen = trial9.walk("second", {k: k not in none for k in every})
        self.assertEqual((len(again), none & {*again}, none <= {*seen}), (40, set(), True))
        self.assertEqual(again[:2], [k for k in every if every[k] == trial9.TASKS[0]][1:3])
        few = {k: every[k] != "bin" for k in every}                                             # a task without a plan leaves its places to the others
        self.assertEqual(Counter(every[k] == "bin" for k in trial9.walk("second", few)[0]), {False: 40})

    def test_a_request_in_the_way_has_to_be_planned_first(self):
        every = trial9.pool("second")
        run, _ = trial9.walk("second", dict.fromkeys(every, True))
        for k in (run[0], run[27], run[-1]):
            with self.assertRaisesRegex(ValueError, f"{k[0]} {k[1]}, isn't planned"):
                trial9.walk("second", {x: True for x in every if x != k})
        trial9.walk("second", {x: True for x in run})                                           # and nothing else has to be

    def test_nothing_fresh_is_planned_before_bar_d_and_the_trace(self):
        for have in ({}, dict(met=False, traced="x"), dict(met=True), dict(met=True, traced="")):
            if have:
                trial9.save("before", have)
            for f in (lambda: [*trial9.planning("second", 1, 1)], lambda: trial9.choose("second", "plans")):
                with self.assertRaisesRegex(ValueError, "No fresh request is planned before two things are done"):
                    f()
        self.assertEqual(len([*trial9.planning("rehearsal", 0, 5)]), 2)                          # used requests may be
        self.open()
        jobs = [*trial9.planning("second", 2, 40)]
        self.assertEqual([len(p["requests"]) for p in jobs], [4] * 11 + [1])
        self.assertEqual(plain(jobs[0]["robots"]), plain(dict(drawn=bodies.DESIGNS["drawn"], simple={})))
        self.assertEqual(plain(jobs[0]["arm"]), arms("r8"))
        with mock.patch.object(verdict, "STUDY", (*verdict.STUDY, "sight")), self.assertRaisesRegex(ValueError, "still a study"):
            [*trial9.planning("second", 1, 1)]
        self.given(first=self.planned(each=2, whole=40))
        rest = [k for p in trial9.planning("second", 3, 50, "first") for k in p["requests"]]
        self.assertFalse({*rest} & {tuple(k) for p in jobs for k in p["requests"]})

    def test_the_choice_is_written_once_and_says_who_had_no_plan(self):
        self.open()
        every = [*trial9.pool("second")]
        cup = [k for k in every if trial9.pool("second")[k] == "cup"]
        self.given(plans=self.planned(refused=lambda k, robot: "no_path" if k == cup[0] and robot == "drawn" else None))
        said = self.say(trial9.choose, "second", "plans")
        z = trial9.known("second")
        self.assertEqual((z["looked"], z["could"], z["no_plan"]["drawn"], z["no_plan"]["simple"]), (41, 525, [[*cup[0], "cup", "no_path"]], []))         # on one robot is enough
        self.assertIn(f"cup {cup[0][0]} {cup[0][1]}", said)
        self.assertEqual((len(z["run"]), {*z["task"].values()}, z["commits"]), (40, {*trial9.TASKS}, dict(plans="c")))
        self.assertGreaterEqual(min(z["tasks"].values()), 2)
        self.assertEqual({tuple(k) for k in z["run"]} & {*unused.left()}, set())                # from now on they are used
        self.assertEqual([*trial9.pool("second")], every)                                       # and the order of the draw is what it was
        with self.assertRaisesRegex(ValueError, "one draw"):
            trial9.choose("second", "plans")

    def test_plans_of_another_kind_are_refused(self):
        self.open()
        good = self.planned()
        other, robots = copy.deepcopy(good), copy.deepcopy(good)
        other[3]["params"]["arm"]["options"]["sight"]["second"] = True
        robots[0]["params"]["robots"]["drawn"]["hand"] = "broad"
        two = [*good[:-1], dict(good[-1], commit="d")]
        broke = [*good[:-1], dict(good[-1], status="error", record=None)]
        self.given(other=other, robots=robots, two=two, broke=broke, none=[])
        for name, what in (("other", "another arm"), ("robots", "another robot"), ("two", "2 commits"), ("broke", "Planning broke"), ("none", "0 commits")):
            with self.assertRaisesRegex(ValueError, what):
                trial9.choose("second", name)
        self.assertFalse(trial9.file("second").exists())

    def test_the_thirty_of_candidate_8_stay_what_they_were(self):
        """They were drawn from what rounds 7 and 8 had run by then, so the 40 of this round must not get among them."""
        run, before = candidate8.draw(), unused.run()
        z = self.chosen()
        self.assertEqual((candidate8.draw(), unused.run()), (run, before))
        self.assertEqual({*unused.later()}, {tuple(k) for k in z["run"]})
        self.assertEqual(len(unused.left()), len(unused.pool()) - len(before) - 40)

    def test_which_hands_grip(self):
        s = lambda name, grip="": SimpleNamespace(name=name, grip=grip)
        self.assertEqual(trial9.grips([s("Reach"), s("Grip", "b"), s("Lift", "b")]), "b")
        self.assertEqual(trial9.grips([s("Grip", "ab"), s("Lift", "ab")]), "ab")
        self.assertEqual(trial9.grips([s("Grip", "a"), s("Receive", "ab"), s("Yield", "b")]), "ab")


class List(Fake):
    def test_two_hundred_jobs(self):
        z, jobs = self.chosen(), [*trial9.jobs("second")]
        robot, arm = (lambda p: "drawn" if "wrist" in p else "simple"), (lambda p: next(k for k in trial9.ARMS if plain(p["options"]) == arms(k)["options"]))
        self.assertEqual(Counter((robot(p), arm(p)) for p in jobs), {("drawn", "r7"): 40, ("drawn", "r8"): 40, ("drawn", "second"): 40, ("simple", "r8"): 40, ("simple", "second"): 40})
        self.assertEqual({(robot(p), arm(p)): p["conditions"] for p in jobs}, {("drawn", "r7"): ["none", "firstbuild"], ("drawn", "r8"): ["none", "firstbuild", "firstbuild-turned"], ("drawn", "second"): ["none", "firstbuild", "firstbuild-turned"],
                                                                               **{("simple", k): ["none", "mid", "firstbuild", "firstbuild-high", "mid-turned", "firstbuild-turned"] for k in ("r8", "second")}})
        self.assertEqual(sum(len(p["conditions"]) for p in jobs), 800)
        self.assertEqual({(p["set"], p["index"]) for p in jobs}, {tuple(k) for k in z["run"]})
        for p in jobs:
            self.assertEqual(plain(p["planner"]), arms(arm(p))["planner"])
            self.assertEqual("keep" in p, arm(p) != "r7")                                       # who looks is recorded, and only who looks
            self.assertNotIn("study", p)
            if "keep" in p:
                self.assertEqual((p["entry"], p["keep"]["robot"], p["keep"]["arm"]), (trial9.ENTRY[robot(p)], robot(p), arm(p)))
            made = {k: p[k] for k in ("body", "hand", "wrist") if k in p}
            self.assertEqual(plain(made), plain(trial9.ROBOTS[robot(p)]))
        self.assertEqual(len({trial9.text(p) for p in jobs}), 200)

    def test_who_runs_through_what(self):
        from bodies import trial
        from study18 import record
        seen, was = [], record.HOME
        with mock.patch.object(record, "one", lambda p: seen.append(("record", p, record.HOME))), mock.patch.object(trial, "one", lambda p: seen.append(("trial", p, record.HOME))):
            trial9.one(dict(keep={}, x=1))
            trial9.one(dict(x=2))
        self.assertEqual([x[0] for x in seen], ["record", "trial"])
        self.assertEqual((seen[0][2], seen[1][2], record.HOME), (trial9.home(), was, was))
        self.assertIn("round9-looks", trial9.home().parts)


class Read(Fake):
    """Every run is delivered without a press, and every hand stands 1 mm off, unless ``change`` says something else."""

    def setUp(self):
        super().setUp()
        self.z = self.chosen()
        self.patch(mock.patch.object(trial9, "off", lambda r: r["made"]))
        self.patch(mock.patch("score.why.first", lambda r: (0., [(1., 0, "something")])))

    def ran(self, change=lambda robot, arm, n, c: None, status=lambda robot, arm, n: "done", tries=2, **more):
        out = []
        for j, p in enumerate(plain([*trial9.jobs("second")])):
            robot, arm = "drawn" if "wrist" in p else "simple", next(k for k in trial9.ARMS if p["options"] == arms(k)["options"])
            n, name, runs = self.z["run"].index([p["set"], p["index"]]), f"{p['set']} {p['index']}", []
            for c in p["conditions"]:
                q = dict(dict(ok=True, press=1., broke=None, off={h: 1. for h in self.z["hands"][name][robot]}, refusal=None, looks=[], exposed=[3.], given=1, planned=1, study=arm != "r7", stepper="c"), **(change(robot, arm, n, c) or {}))
                q["off"] = dict(q["off"], a=q["a"]) if "a" in q else q["off"]
                m = dict(end_s=40., broke=q["broke"], press=dict(peak_N=q["press"], push_N=1., phase="Land", thing="table"), step_max_ms=900., extra=dict(sight=5.))
                if arm != "r7":
                    m.update(frames=dict(planned=q["planned"], exposed=q["exposed"], given=q["given"]), sight=[dict(t=3., true_mm={"a": [0., 0., 0.], "b": [0., 0., 0.]})], controller=dict(sight=dict(looks=q["looks"])))
                runs.append(dict(condition=dict(name=c), delivered_with_touch=q["ok"], executed=q["refusal"] is None, refusal=q["refusal"], cause="" if q["ok"] else "slip", hashes=dict(path=f"{robot} {name}", final="f"), stepper=q["stepper"],
                                 request=dict(task=self.z["task"][name], familiar=True, study=q["study"]), metrics=m, made=q["off"]))
            s = status(robot, arm, n)
            out.append(dict(dict(params=p, job=j, status=s, commit="c" * 40, attempt=tries if s != "done" else 1, entry="plant.trial9:one", record=dict(runs=runs) if s == "done" else None), **more))
        return out

    def lines(self, got):
        return mock.patch.object(trial9, "lines", lambda batch: iter(got))

    def bars(self, *a, **k):
        """{bar: met}, and everything that the reader prints"""
        with self.lines(self.ran(*a, **k)):
            z, _ = trial9.rows("second", "x")
            said = self.say(trial9.read, "second", "x")
        got = {k: good for k, good, _ in trial9.judge(z)}
        self.assertEqual("second: STAYS" in said, all(got.values()))
        self.assertEqual("second: OUT" in said, not all(got.values()))
        for k, good in got.items():
            self.assertIn(f"  {k} {'met' if good else 'MISSED'}: ", said)
        return got, said

    def missed(self, *a, **k):
        return [k for k, good in self.bars(*a, **k)[0].items() if not good]

    @staticmethod
    def far(drawn, simple, mm=5., where=("firstbuild",)):
        """So many requests with one hand so far off, of (candidate 8, the new form) on each robot"""
        def change(robot, arm, n, c):
            if arm != "r7" and c in where and n < dict(drawn=drawn, simple=simple)[robot][arm == "second"]:
                return dict(a=mm)
        return change

    def test_accuracy_at_its_edge(self):
        met, said = self.bars(self.far((4, 2), (4, 2)))
        self.assertEqual(met, dict(A=True, A2=True, B=True, C=True))
        self.assertIn("both robots 8 -> 4 of ", said)
        self.assertEqual(self.missed(self.far((4, 2), (4, 3))), ["A"])                           # 5 of 8 is more than half
        self.assertEqual(self.missed(self.far((1, 2), (9, 2))), ["A"])                           # half on both together, but more on one robot
        self.assertEqual(self.missed(self.far((0, 0), (0, 0))), [])
        self.assertEqual(self.missed(self.far((0, 1), (4, 0))), ["A"])
        self.assertEqual(self.missed(self.far((0, 40), (0, 40), 4.)), [])                        # 4.0 mm is not more than 4.0

    def test_far_hands_and_the_turned_camera(self):
        two = lambda *given: lambda *a: next((x for f in given if (x := f(*a))), None)
        many = self.far((20, 0), (20, 0), 5., ("none",))
        self.assertEqual(self.missed(two(many, self.far((1, 1), (0, 0), 9.))), [])
        self.assertEqual(self.missed(two(many, self.far((0, 1), (0, 0), 9.))), ["A2"])
        self.assertEqual(self.missed(two(many, self.far((0, 0), (0, 1), 8.))), [])                # 8.0 is not more than 8
        self.assertEqual(self.missed(two(many, self.far((0, 1), (0, 0), 5., ("firstbuild-turned",)))), ["A2"])
        self.assertEqual(self.missed(two(many, self.far((0, 0), (0, 1), 5., ("mid-turned",)))), ["A2"])
        self.assertEqual(self.missed(two(many, self.far((3, 3), (2, 2), 5., ("firstbuild-turned",)))), [])

    def test_unequal_ends(self):
        many = self.far((20, 0), (20, 0), 5., ("none",))

        def gone(whom, mm=1.):
            """The hands of one request don't come to the grip with this arm on the drawn robot, and stand so far off with the other one"""
            def change(robot, arm, n, c):
                if (robot, n, c) == ("drawn", 30, "firstbuild") and arm != "r7":
                    return dict(off={} if arm == whom else {"a": mm})
                return many(robot, arm, n, c)
            return change
        some = lambda change: trial9.hands([x for x in trial9.pairs(self.count(change)) if x[0] == "drawn" and x[1][2] == "firstbuild" and x[1][:2] == tuple(self.z["run"][30])])
        self.assertEqual([x[3:] for x in some(gone("second"))], [(1., math.inf)])                 # wrong for the new form, however well it stood before
        self.assertEqual([x[3:] for x in some(gone("r8", 9.))], [(0., 9.)])                       # its own error, and right for candidate 8
        self.assertEqual([x[3:] for x in some(gone("r8"))], [(0., 1.)])
        self.assertEqual(self.missed(gone("second")), ["A2"])                                      # more than 8 mm off, too
        self.assertEqual(self.missed(gone("r8", 9.)), ["A2"])
        self.assertEqual(self.missed(gone("r8")), [])
        self.assertIn("did not come to its grip", self.bars(gone("second"))[1])

    def count(self, change, **more):
        with self.lines(self.ran(change, **more)):
            return trial9.rows("second", "x")[0]

    def test_deliveries(self):
        def lost(**who):
            """{robot_arm: conditions in which the first request isn't delivered}"""
            return lambda robot, arm, n, c: dict(ok=False) if n == 0 and c in who.get(f"{robot}_{arm}", ()) else None
        self.assertEqual(self.missed(lost(drawn_second=["firstbuild"])), ["B"])
        self.assertEqual(self.missed(lost(simple_second=["mid-turned"])), ["B"])                   # every condition counts, the turned camera too
        self.assertEqual(self.missed(lost(drawn_second=["firstbuild"], simple_r8=["mid", "none"])), ["B"])     # each robot by itself
        self.assertEqual(self.missed(lost(drawn_second=["firstbuild"], drawn_r8=["firstbuild-turned"])), [])    # but summed over its conditions
        self.assertEqual(self.missed(lost(drawn_second=["none"], drawn_r8=["firstbuild"])), ["B"])  # at none also against candidate 7
        self.assertEqual(self.missed(lost(drawn_second=["none"], drawn_r8=["firstbuild"], drawn_r7=["none"])), [])
        _, said = self.bars(lost(drawn_second=["firstbuild"], simple_r8=["mid-turned"]))
        k = " ".join(map(str, self.z["run"][0]))
        self.assertIn(f"LOST drawn {self.z['task'][k]} {k} firstbuild: slip, 1.0 s something. Hands a 1.0", said)
        self.assertIn(f"won  simple {self.z['task'][k]} {k} mid-turned: slip", said)
        self.assertIn("won 1 (turned camera 1), lost 1 (turned camera 0) of 360", said)

    def test_presses(self):
        def press(old, new, **more):
            return lambda robot, arm, n, c: dict(press=11., **more) if (robot, c) == ("simple", "mid") and n < dict(r7=0, r8=old, second=new)[arm] else None
        self.assertEqual(self.missed(press(3, 5)), [])
        self.assertEqual(self.missed(press(3, 6)), ["C"])
        _, said = self.bars(press(1, 2))
        self.assertIn("both robots 1 -> 2", said)
        self.assertEqual(said.count("  above: simple"), 1)
        self.assertNotIn("C", self.missed(press(0, 6, ok=False)))                                  # only delivered runs count

    def test_a_lost_job_counts_against_the_new_form(self):
        lost = lambda *who: dict(status=lambda robot, arm, n: "timeout" if (robot, arm, n) in who else "done")
        z = self.count(lambda *a: None, **lost(("drawn", "second", 0)))
        k = (*self.z["run"][0], "none")
        self.assertEqual((z["drawn", "second"][k]["ok"], {*z["drawn", "second"][k]["off"].values()}), (False, {math.inf}))
        self.assertEqual(self.missed(**lost(("drawn", "second", 0))), ["A", "A2", "B"])
        z = self.count(lambda *a: None, **lost(("simple", "r8", 0)))
        self.assertEqual((z["simple", "r8"][k]["ok"], {*z["simple", "r8"][k]["off"].values()}), (True, {0.}))
        self.assertEqual(self.missed(lambda robot, arm, n, c: dict(ok=False) if (robot, n, c) == ("simple", 0, "mid") else None, **lost(("simple", "r8", 0))), ["B"])        # delivered, though it never ran
        self.assertEqual(self.missed(lambda robot, arm, n, c: dict(ok=False) if (robot, n, c) == ("drawn", 0, "none") else None, **lost(("drawn", "r7", 0))), ["B"])
        hard_ = lambda robot, arm, n, c: dict(press=11.) if n == 0 and arm != "r7" else None       # candidate 8 pressed in 9 runs of the first request, the new form too
        self.assertEqual(trial9.presses(trial9.pairs(self.count(hard_))), [9, 9])
        self.assertEqual(trial9.presses(trial9.pairs(self.count(hard_, **lost(("simple", "second", 0))))), [3, 3])        # what it lost doesn't make room for others
        self.assertEqual(trial9.presses(trial9.pairs(self.count(hard_, **lost(("simple", "r8", 0))))), [3, 9])
        with self.assertRaisesRegex(ValueError, "no result after one try: simple r8"):
            self.count(lambda *a: None, tries=1, **lost(("simple", "r8", 0)))

    def test_a_broken_program_is_a_failure_of_its_side_and_is_named(self):
        broke = lambda robot, arm, n, c: dict(ok=False, broke="controller", off={}) if (robot, arm, n, c) == ("drawn", "r8", 0, "firstbuild") else dict(ok=False) if (robot, arm, n, c) == ("drawn", "second", 1, "firstbuild") else None
        met, said = self.bars(broke)
        self.assertEqual([k for k, good in met.items() if not good], [])
        self.assertIn("broken programs: 1 runs; candidate 8 drawn", said)
        self.assertRegex(said.split("once more as if")[1], "B MISSED")                             # and then the bars once more
        self.assertRegex(said, "second: STAYS")

    def test_what_is_no_score_is_refused(self):
        first = lambda **what: lambda robot, arm, n, c: what if (robot, arm, n, c) == ("simple", "second", 0, "mid") else None
        for change, why in ((first(exposed=[3., 5.], given=0), "2 frames exposed, 0 given"), (first(planned=2), "no check of its frames"), (first(study=False), "is no study"), (first(stepper="python"), "stepper python")):
            with self.assertRaisesRegex(ValueError, why):
                self.count(change)
        with self.assertRaisesRegex(ValueError, "is a study"):
            self.count(lambda robot, arm, n, c: dict(study=True) if arm == "r7" else None)
        with self.assertRaisesRegex(ValueError, "ran as score.run:one"):
            self.count(lambda *a: None, entry="score.run:one")
        good = self.ran()
        other = copy.deepcopy(good)
        other[7]["params"]["options"]["feel"]["beside"] = .02
        more = [*good, dict(good[0], params=dict(good[0]["params"], index=9999))]
        for got, why in (([*good[:-1], dict(good[-1], commit="d" * 40)], "more than one commit"), (other, "other parameters"), (more, "not in the list"), (good[:-1], "not finished: 1 of 200")):
            with self.lines(got), self.assertRaisesRegex(ValueError, why):
                trial9.rows("second", "x")
        with self.lines(good):
            self.assertEqual(trial9.rows("second", "x")[1], "c" * 40)

    def test_why_a_look_was_not_believed(self):
        good = dict(at="Reach", hand="a", off_mm=[3., 4., 0.], points=900, rest_mm=.4, std_mm=1., through=.02, margin=.3, used=True)
        odd = [dict(good, used=False, **x) for x in (dict(std_mm=2.4), dict(rest_mm=.9), dict(through=.2), dict(margin=.01), dict(off_mm=[20., 20., 0.]), {})] + [dict(at="Enter", hand="b", used=False), dict(at="Enter", why="no frame")]
        r = dict(metrics=dict(controller=dict(sight=dict(looks=[good, *odd]))))
        self.assertEqual([x[2] for x in trial9.looks(r, "second")], [None, "not known well enough", "fits badly", "the camera looks through the arm", "another place fits as well", "too large", "differs from what the looks before let expect", "no hand found", "no frame"])
        _, said = self.bars(lambda robot, arm, n, c: dict(looks=[good, odd[2]]) if (arm, n, c) == ("second", 0, "none") else None)
        self.assertIn("looks of the new form: 2 of 4 not believed (turned camera 0 of 0): 2 the camera looks through the arm", said)

    def test_the_outcome_is_written_once(self):
        with self.lines(self.ran(self.far((4, 2), (4, 2)))):
            said = self.say(trial9.read, "second", "x", "write")
            z = trial9.known("second")
            with self.assertRaisesRegex(ValueError, "written already"):
                self.say(trial9.read, "second", "x", "write")
        self.assertEqual((z["state"], z["batch"], z["commit"], len(z["run"])), ("stays", "x", "c" * 40, 40))
        self.assertTrue(all(x.startswith("met: ") for x in z["bars"].values()))
        self.assertEqual((z["counts"]["drawn firstbuild"]["off"]["4 mm"], z["counts"]["drawn firstbuild"]["delivered"], z["candidate7"]), ([4, 2], [40, 40], dict(none=40, firstbuild=40)))
        for x in (*BARS.splitlines(), DECIDES, "Requests that nobody had run before", "turned camera", "longest step 900 ms", "sight took at most 5.0 s", "all conditions, hands off by more than: 3 mm", *(f"\n{t}: " for t in trial9.TASKS)):
            self.assertIn(x, said)
        self.assertRegex(said, "the program that ran is the one that was planned before the draw in 720 of 720 runs")

    def test_a_rehearsal_decides_nothing(self):
        self.given(plans=self.planned("rehearsal", 0, 28))
        self.say(trial9.choose, "rehearsal", "plans")
        z = trial9.known("rehearsal")
        self.assertEqual((len(z["run"]), [tuple(k) for k in z["run"]]), (4, [*trial9.pool("rehearsal")][:4]))
        self.assertEqual(len([*trial9.jobs("rehearsal")]), 20)
        self.assertEqual({p["keep"]["why"] for p in trial9.jobs("rehearsal") if "keep" in p}, {"round9 rehearsal"})


class Off(unittest.TestCase):
    """How far off a hand is as its jaws begin to close: what was truly off then, and the correction as far as the arm made it."""

    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.home = Path(d.name)
        (self.home / "runs").mkdir()
        p = mock.patch.object(trial9, "home", lambda: self.home)
        p.start()
        self.addCleanup(p.stop)

    def run_(self, phases, true, arms="ab", looks=2):
        segments = [dict(name=n, grip=g) for n, g in (("Reach", ""), ("Enter", ""), ("Grip", "a"), ("Receive", "ab"), ("Yield", "b"))]
        meta = dict(segments=segments, phases=phases, looks=[dict(arms=arms)] * looks)
        with open(self.home / "runs" / "x.npz", "wb") as f:
            np.savez_compressed(f, meta=np.frombuffer(json.dumps(meta).encode(), dtype=np.uint8))
        sha = hashlib.sha256((self.home / "runs" / "x.npz").read_bytes()).hexdigest()
        return dict(study18=dict(run="x", looks=looks, sha256=sha, true=dict(looks=[], phases=[dict(phase=n, hands={k: dict(true_mm=v) for k, v in h.items()}) for n, h in true])))

    def test_the_true_offset_and_the_correction_in_force(self):
        force = lambda n, a, share: dict(phase=n, goals=dict(a=a, b=[0., 0., 0., 0.]), now=dict(a=share, b=[1.] * 4))
        r = self.run_([force("Enter", [9., 9., 9., 0.], [1.] * 4), force("Grip", [-.006, .002, -.004, 0.], [1., 1., .5, 1.])],
                      [("Enter", dict(a=[50., 0., 0.], b=[50., 0., 0.])), ("Grip", dict(a=[6., 1., 4.], b=[3., 0., 4.])), ("Receive", dict(a=[0., 0., 0.], b=[0., 6., 8.]))])
        got = trial9.off(r)
        self.assertEqual([*got], ["a", "b"])
        self.assertAlmostEqual(got["a"], math.hypot(0., 3., 2.))                                    # at Grip, where its jaws close, and the height only by half
        self.assertAlmostEqual(got["b"], 10.)                                                       # its own grip comes later, and nothing was in force there
        self.assertEqual([*trial9.off(self.run_([], [("Enter", dict(a=[0.] * 3, b=[0.] * 3)), ("Grip", dict(a=[1., 0., 0.], b=[0.] * 3))]))], ["a"])       # the run ended before the second hand came
        self.assertEqual([*trial9.off(self.run_([], [("Grip", dict(a=[1., 0., 0.], b=[0.] * 3)), ("Receive", dict(a=[0.] * 3, b=[0.] * 3))], arms="a"))], ["a"])
        self.assertEqual((trial9.off(dict()), trial9.off(self.run_([], [], looks=0))), ({}, {}))

    def test_a_file_of_another_run_is_refused(self):
        r = self.run_([], [("Grip", dict(a=[1., 0., 0.], b=[0.] * 3))])
        r["study18"]["sha256"] = "0" * 64
        with self.assertRaisesRegex(ValueError, "not the file that this run wrote"):
            trial9.off(r)


class Before(Fake):
    """Bar D on made-up lists: three requests on each robot, all hand-overs, and one more."""

    def check(self, state=lambda robot, n, c: "f", tasks="handoff", six=0, frames=1, commit=lambda robot: "c", moved=lambda n: True):
        now = {robot: [("stored", dict(set="dev150", index=n), dict(set="dev150", index=n, conditions=["none", "firstbuild"], **ARM), ()) for n in some] for robot, some in dict(simple=(0, 1, 2), drawn=(3, 4, 5), more=(6,)).items()}
        kind = lambda n: tasks if isinstance(tasks, str) else tasks[n]
        run = lambda n, c, f: dict(request=dict(task=kind(n), study=False), condition=dict(name=c), executed=moved(n), delivered_with_touch=True, hashes=dict(final=f), metrics=dict(frames=dict(planned=1, exposed=[3.], given=frames), sight=[{}]))

        def runs(batch, want):
            p, robot = want[0], "simple" if want[0]["index"] < 3 else "drawn" if want[0]["index"] < 6 else "more"
            return {(p["set"], p["index"], c): run(p["index"], c, "f" if batch == "stored" else state(robot, p["index"], c)) for c in ("none", "firstbuild")}

        def lines(batch):
            robot = {"s": "simple", "d": "drawn", "m": "more"}.get(batch)
            return iter([dict(params=p, entry=trial9.ENTRY["simple" if robot == "simple" else "drawn"], status="done", commit=commit(robot), record=dict(runs=[run(p["index"], c, "f") for c in p["conditions"]])) for _, _, p, _ in now[robot]] if robot else [dict(commit=commit("off"))])
        with mock.patch.object(trial9, "same", lambda robot: now[robot]), mock.patch.object(trial9, "lines", lines), mock.patch.object(trial9.same8, "runs", runs), mock.patch.object(trial9.same8, "check", lambda *a: six):
            code = []
            said = self.say(lambda: code.append(trial9.check("s", "d", "m", "o", "write")))
        return code[0], said, trial9.known("before")

    def test_met_and_missed(self):
        code, said, z = self.check()
        self.assertEqual((code, z["met"], z["runs"], z["equal"], z["moved"], len(z["handovers_that_moved"]), z["frames_checked"], z["with_sight"]), (0, True, 14, 14, 14, 7, 14, 14))
        self.assertIn(BARS.splitlines()[-1] + "\n  met", said)
        for more in (dict(state=lambda robot, n, c: "g" if (n, c) == (4, "none") else "f"), dict(tasks=["handoff"] * 3 + ["cup"] * 4), dict(moved=lambda n: n < 3), dict(six=1), dict(commit=lambda robot: robot)):
            code, said, z = self.check(**more)
            self.assertEqual((code, z["met"]), (1, False), more.keys())
            self.assertIn("\n  MISSED", said)
        with self.assertRaisesRegex(ValueError, "frames exposed"):                                  # a look without its check stops the reading
            self.check(frames=-1)

    def test_the_trace_stands_beside_it_and_outlives_a_second_check(self):
        self.check()
        with self.assertRaises(ValueError):
            trial9.traced()
        trial9.traced("an", "agent", "read", "it")
        self.assertEqual((trial9.known("before")["traced"], trial9.known("before")["met"]), ("an agent read it", True))
        self.assertEqual(self.check()[2]["traced"], "an agent read it")
        trial9.shut("second")


class Outcome(unittest.TestCase):
    """What was read once, by its file: nothing is counted again here."""

    def test_the_form_is_out_and_no_candidate_has_it(self):
        z = trial9.known("second")
        self.assertEqual((z["state"], len(z["run"]), {k: x.split(":")[0] for k, x in z["bars"].items()}), ("out", 40, dict(A="met", A2="met", B="MISSED", C="MISSED")))
        total = lambda key, which=lambda c: True, n=(0, 1): [sum(x[key][i] for c, x in z["counts"].items() if which(c)) for i in n]
        off = [sum(x["off"]["4 mm"][i] for x in z["counts"].values()) for i in (0, 1)]
        self.assertEqual((off, sum(x["hands"] for x in z["counts"].values()), sum(x["runs"] for x in z["counts"].values())), ([170, 78], 459, 360))
        self.assertEqual((total("delivered"), total("above_10N"), total("above_10N", lambda c: c.endswith("turned"))), ([349, 351], [11, 17], [2, 7]))
        self.assertGreater(total("above_10N")[1], total("above_10N")[0] + trial9.MORE)
        self.assertEqual((z["candidate7"]["none"], z["counts"]["drawn none"]["delivered"][1]), (38, 37))
        self.assertEqual((len(z["won"]), z["lost"]), (3, [["drawn", "fresh7", 234, "none"]]))
        self.assertFalse(sight.Settings().second)
        self.assertEqual(candidate8.OPTIONS["sight"], dict(skip=["shelf"]))
        for x in (fitted.__doc__, trial9.__doc__):
            self.assertIn("OUT", x)

    def test_its_requests_are_used_now(self):
        self.assertFalse({tuple(k) for k in trial9.known("second")["run"]} & {*unused.left()})


ARM = plain(candidate8.ARMS["r8"])

if __name__ == "__main__":
    unittest.main()
