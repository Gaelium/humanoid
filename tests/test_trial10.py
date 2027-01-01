"""The tool of the one trial of the step look of round 10 (plant/trial10.py) and its plan. Made-up plans and results, no physics. Fresh requests are handled by their names alone: none is planned or looked at here."""
from collections import Counter
import contextlib
import copy
import dataclasses
import hashlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest import mock

import bodies
import control
from control import fitted, sight
from plant import attempts, candidate8, trial8, trial9, trial10, unused
from robot.home_layout import FULL
from score import controllers, verdict

ONE_HAND = "block", "cup", "cupboard", "drawer", "mug", "palmbrush", "rack", "scrubber", "sink", "spoon"
BARS = """GAIN (what the step is for). In TIGHT, over the nine runs of each request on both robots: requests where `look` delivers more runs than candidate 8, less those where it delivers fewer, are at least 5, AND runs won less runs lost are at least 8. Chance to pass: a step that changes no run 0; a step that moves as much as this one but is worth nothing 8 to 9 of 100; a step as good as on the used runs 59 to 85 of 100. With only 24 tight requests (reckoned beside 26 wide ones) the last figure is 45 to 74.
NO HARM TO DELIVERIES. In WIDE, both robots, all conditions, turned camera included: `look` delivers at most 3 of the 216 runs fewer than candidate 8. Chance to pass: a step that changes no run 100 of 100; worthless but moving 91 to 95; as on the used runs 98 to 100. A step that loses one run in twenty passes in about 1 of 100 if the losses are scattered, about 1 in 10 if they come in threes, and about 3 in 10 if whole requests are lost. So whole-request losses are the weak side of this bar.
PRESSES. Over both groups, both robots and all conditions (486 runs): delivered runs above 10 N with `look` are at most 4 more than with candidate 8. The 4 is the smallest number that a worthless but moving step passes in at least 8 of 10 cases (83 to 88; with 3 it would be 76 to 82, reckoned for 32 and 26 requests). Chance to pass: a step that changes no run 100; as on the used runs only 46 of 100. This is the bar most likely to put the step out.
ALL THREE TOGETHER: a worthless but moving step 6 to 8 of 100, a step as good as on the used runs 28 to 39 of 100. Where two figures stand, the first takes both robots to win and lose together on a request, the second takes them to be independent.
For the lead, not a bar: if presses were counted only among runs that both sides deliver (at most 4 more) and of the newly delivered runs at most one in five might press above 10 N, as in the trial of `nearer`, a step as on the used runs would pass in 57 to 63 of 100 and a worthless one in 78 to 86. That is weaker than your order as written, so I did not choose it.""".splitlines()
plain = lambda x: json.loads(json.dumps(x))
arms = lambda k: plain(trial10.ARMS[k])


class Plan(unittest.TestCase):
    def test_what_each_of_the_15_tasks_gets(self):
        """The third form for one article in one hand and for hand-overs. Bowls, plates and bins keep the look of candidate 8, shelves get none."""
        self.assertEqual(len(FULL), 15)
        was, now = (trial10.ARMS[k]["options"]["sight"] for k in trial10.ARMS)
        for task in FULL:
            got, before = control.chosen(now, task), control.chosen(was, task)
            if task in (*ONE_HAND, "handoff"):
                self.assertEqual(got, dict(second=True, sent=True), task)
            elif task in trial10.TWO:
                self.assertEqual((bool(got), got), (True, before), task)
            else:
                self.assertEqual((task, got, before), ("shelf", False, False))
            self.assertEqual(trial8.looks(trial10.ARMS["look"], task), trial8.looks(trial10.ARMS["r8"], task))
        self.assertEqual({*trial10.TASKS}, {*ONE_HAND, "handoff"})
        self.assertLessEqual({*trial10.PLAN["narrow"]}, {*trial10.TASKS})

    def test_the_arms_differ_in_sight_alone(self):
        new, old = arms("look"), arms("r8")
        self.assertEqual(old, plain(dict(options=candidate8.OPTIONS, planner=candidate8.PLANNER["camera"])))
        self.assertEqual(new["options"]["sight"], trial10.PLAN["form"]["options"]["sight"])
        new["options"].pop("sight"), old["options"].pop("sight")
        self.assertEqual(new, old)
        self.assertEqual(candidate8.OPTIONS["sight"], dict(skip=["shelf"]))                     # and building it left candidate 8 alone

    def test_it_is_off_by_default_and_nothing_was_tuned(self):
        s = sight.Settings()
        self.assertEqual((s.second, s.sent), (False, False))
        self.assertEqual(plain({k: getattr(s, k) for k in trial10.PLAN["settings"]}), trial10.PLAN["settings"])
        self.assertEqual(plain(dataclasses.asdict(fitted.Settings())), trial9.PLAN["settings"])
        self.assertEqual(attempts.LIMIT["sight"], trial10.PLAN["settings"]["limit"])
        for task in trial10.TASKS:
            on = control.chosen(trial10.ARMS["look"]["options"]["sight"], task)
            self.assertEqual(sight.Settings(**on), dataclasses.replace(s, second=True, sent=True))
        self.assertFalse(any(verdict.study(dict(options=dict(x["options"], planner=x["planner"]))) for x in trial10.ARMS.values()))

    def test_the_bars_word_for_word(self):
        self.assertEqual(trial10.words()[:5], BARS)
        self.assertEqual([*trial10.PLAN["bars"]], ["GAIN", "NO HARM", "PRESSES"])
        self.assertEqual(trial10.PLAN["decides"], "All three must hold; one missed and the step goes out.")
        self.assertEqual(trial10.PLAN["numbers"], dict(better=5, won=8, fewer=3, press=4))
        self.assertEqual((trial10.ROOM, trial10.LIMITS, trial10.HANDOVERS, verdict.PRESS_N), (10, (8., 10., 12., 15.), 4, 10.))
        self.assertTrue(trial10.PLAN["expected"].startswith("Written on 1 January 2027, before any fresh request was planned"))
        for x in ("207", "wins 23 and loses 7", "212", "2 to 3", "0 to 1", "about 10 with candidate 8, about 5 more"):
            self.assertIn(x, trial10.PLAN["expected"])

    def test_the_rule_word_for_word(self):
        rule = " ".join(trial10.PLAN["rule"])
        for x in ('sha256("round10|look|SET|INDEX")', 'sha256("round10|look-wide|SET|INDEX")', "the first 30 with room below 10 mm", "From 24 on the same bars hold. From 8 to 23 stop and ask the lead before a run. Below 8: NOT SHOWN",
                  "the first 2 of each of the 11 tasks, then the next 2 of the whole order", "on BOTH robots", "clearance_mm in the notes of candidate 8's plan for the simple robot"):
            self.assertIn(x, rule)
        self.assertEqual(trial10.PLAN["draw"]["look"], dict(tight=30, each=2, wide=24, same_bars_from=24, ask_from=8))

    def test_what_it_takes_for_true_is_said_with_this_arm_alone(self):
        new = [controllers.ASSUMES[k] for k in ("fitted", "sent")]
        said = {k: controllers.assumes(dict(x["options"], planner=x["planner"]), "camera") for k, x in trial10.ARMS.items()}
        self.assertEqual(([x for x in said["look"] if x not in said["r8"]], [x for x in said["r8"] if x not in said["look"]]), (new, []))
        self.assertEqual({x for x in trial10.supposed() if x.startswith("(look)")}, {f"(look) {x}" for x in new})
        for x in ("commands that were sent", "about to send"):
            self.assertIn(x, new[1])
        self.assertNotIn(new[1], controllers.assumes(dict(trial9.ARMS["second"]["options"], planner=trial9.ARMS["second"]["planner"]), "camera"))       # nor by the form of round 9
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            trial10.say()
        for x in ("Everything is simulated", "22 N", "11 N", "16 N", "20 N", "nothing can break", "turned camera", "second form of round 9", *trial10.PLAN["assumes"]):
            self.assertIn(x, out.getvalue())


class Fake(unittest.TestCase):
    """Folders of its own for what the tool writes, and results that nobody ran."""

    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.folder = Path(d.name)
        self.patch(mock.patch.object(unused, "LAST", self.folder / "r10"))

    def patch(self, p):
        p.start()
        self.addCleanup(p.stop)

    def open(self, **more):
        trial10.save("before", dict(dict(met=True, traced="somebody else", lead="yes to both"), **more))

    def given(self, **batches):
        self.patch(mock.patch("simq.store.results", lambda name: plain(batches[name])))

    def say(self, f, *a):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            f(*a)
        return out.getvalue()

    def planned(self, step="look", tight=121, each=3, whole=40, refused=lambda k, robot: None, room=lambda k, n: 5. if n % 3 == 0 else 20., **more):
        """What plant.trial10:plans would give back. Of the order of the group tight every third leaves 5 mm, all others leave 20"""
        task, nth, out = trial10.pool(step, "tight") | trial10.pool(step, "wide"), {k: n for n, k in enumerate(trial10.pool(step, "tight"))}, []
        for p in plain([*trial10.planning(step, tight, each, whole)]):
            rows = [dict(set=n, index=i, task=task[n, i], cell="room", familiar=False, robots={r: dict(refusal=x) if (x := refused((n, i), r)) else dict(refusal=None, path=f"{r} {n} {i}", room_mm=room((n, i), nth.get((n, i), 1000)) + (30. if r == "drawn" else 0.)) for r in trial10.ROBOTS})
                    for n, i in p["requests"]]
            out.append(dict(dict(params=p, status="done", commit="c", record=dict(plans=rows)), **more))
        return out

    def chosen(self, **more):
        self.open()
        self.given(plans=self.planned(**more))
        self.say(trial10.choose, "look", "plans")
        return trial10.known("look")


class Draw(Fake):
    def test_the_pools_and_their_orders(self):
        free = {k: x for k, x in unused.left(but="look").items()}
        tight, wide = (trial10.pool("look", g) for g in trial10.GROUPS)
        self.assertEqual({*tight}, {k for k, (task, home) in free.items() if task in trial10.PLAN["narrow"] and not home})
        self.assertEqual({*wide}, {k for k, (task, _) in free.items() if task in trial10.TASKS})
        self.assertEqual((len(tight), len(wide)), (121, 405))
        for some, word in ((tight, "look"), (wide, "look-wide")):
            self.assertEqual([*some], sorted(some, key=lambda k: hashlib.sha256(f"round10|{word}|{k[0]}|{k[1]}".encode()).hexdigest()))
        self.assertFalse({k[0] for k in wide} - {"fresh7", "homesthree", "homesfour", "homesfive"})
        for g in trial10.GROUPS:                                                                # a rehearsal takes used requests alone
            used = trial10.pool("rehearsal", g)
            self.assertFalse({*used} & {*wide})
            self.assertEqual({k[0] for k in used}, {"dev150", "once01", "once02", "once03"})
        for a in (("third", "tight"), ("look", "all")):
            with self.assertRaises(ValueError):
                trial10.pool(*a)

    def test_the_walk_and_the_10_mm(self):
        tight, wide = (trial10.pool("look", g) for g in trial10.GROUPS)
        rooms = {k: 20. for k in wide} | {k: 5. for n, k in enumerate(tight) if n % 3 == 0}
        run, looked = trial10.walk("look", rooms)
        self.assertEqual((run["tight"], looked["tight"]), ([*tight][::3][:30], [*tight][:88]))
        self.assertEqual((len(run["wide"]), len({*run["wide"]}), {*run["wide"]} & {*run["tight"]}), (24, 24, set()))
        for n, t in enumerate(trial10.TASKS):
            self.assertEqual(run["wide"][2 * n:2 * n + 2], [k for k in wide if wide[k] == t and rooms[k] == 20.][:2])
        self.assertEqual(run["wide"][22:], [k for k in wide if rooms[k] == 20. and k not in run["wide"][:22]][:2])
        first = [*tight][0]
        for mm, there in ((9.99, True), (10., False), (None, False)):                           # below 10, and no plan on one robot is no room at all
            self.assertEqual(first in trial10.walk("look", rooms | {first: mm})[0]["tight"], there, mm)
        k = run["wide"][0]
        for mm, there in ((10., True), (9.99, False), (None, False)):
            self.assertEqual(k in trial10.walk("look", rooms | {k: mm})[0]["wide"], there, mm)
        few = {k: 5. if x == 5. or wide[k] == "drawer" else x for k, x in rooms.items()}         # a task without two such requests leaves its places to the next ones
        run = trial10.walk("look", few)[0]["wide"]
        self.assertEqual((len(run), Counter(wide[k] for k in run)["drawer"]), (24, 0))

    def test_a_request_in_the_way_has_to_be_planned_first(self):
        tight, wide = (trial10.pool("look", g) for g in trial10.GROUPS)
        rooms = {k: 20. for k in wide} | {k: 5. for n, k in enumerate(tight) if n % 3 == 0}
        run, looked = trial10.walk("look", rooms)
        for g, k in (("tight", looked["tight"][1]), ("tight", run["tight"][-1]), ("wide", run["wide"][0]), ("wide", run["wide"][-1])):
            with self.assertRaisesRegex(ValueError, f"{k[0]} {k[1]}, isn't planned"):
                trial10.walk("look", {x: v for x, v in rooms.items() if x != k})
        need = {k for g in trial10.GROUPS for k in looked[g]}
        self.assertEqual(trial10.walk("look", {k: rooms[k] for k in need}), (run, looked))       # and nothing else has to be

    def test_nothing_fresh_is_planned_before_all_three(self):
        for lack in ({}, dict(met=False), dict(traced=""), dict(lead=None)):
            if lack:
                self.open(**lack)
            for f in (lambda: [*trial10.planning("look", 1, 1, 1)], lambda: trial10.choose("look", "plans")):
                with self.assertRaisesRegex(ValueError, "Not yet: .*No fresh request is planned before three things stand"):
                    f()
        self.assertEqual([len(p["requests"]) for p in trial10.planning("rehearsal", 9, 0, 0)], [8, 1])        # used requests may be
        self.open()
        got = [*trial10.planning("look", 121, 3, 30)]
        self.assertEqual(({len(p["requests"]) for p in got[:-1]}, {*map(tuple, got[0]["requests"])} <= {*trial10.pool("look", "tight")}), ({8}, True))
        self.assertEqual((plain(got[0]["robots"]), plain(got[0]["arm"])), (plain(dict(drawn=bodies.DESIGNS["drawn"], simple={})), arms("r8")))
        every = [k for p in got for k in p["requests"]]
        self.assertEqual(len(every), len({*every}))
        with mock.patch.object(verdict, "STUDY", (*verdict.STUDY, "sight")), self.assertRaisesRegex(ValueError, "still a study"):
            [*trial10.planning("look", 1, 1, 1)]
        self.given(first=self.planned(tight=10, each=0, whole=0))
        self.assertEqual([k for p in trial10.planning("look", 12, 0, 0, "first") for k in p["requests"]], [*trial10.pool("look", "tight")][10:12])

    def test_the_lead_answers_in_the_files(self):
        with self.assertRaises(ValueError):
            trial10.lead("before")
        with self.assertRaises(ValueError):
            trial10.lead("look", "go")                                                          # nothing is drawn yet
        trial10.lead("before", "yes", "to both")
        self.assertEqual(trial10.known("before"), dict(lead="yes to both"))
        with self.assertRaisesRegex(ValueError, "bar D is not written down as met, nobody has traced the new inputs"):
            trial10.shut("look")

    def test_the_choice_is_written_once_and_says_who_had_no_plan(self):
        tight, before = [*trial10.pool("look", "tight")], {*trial9.pool("second")}
        z = self.chosen(refused=lambda k, robot: "no_path" if k == tight[0] and robot == "drawn" else None)
        self.assertEqual((z["supply"], len(z["run"]), Counter(z["group"].values())), ("go", 54, dict(tight=30, wide=24)))
        self.assertEqual((z["no_plan"]["drawn"], z["no_plan"]["simple"]), ([[*tight[0], trial10.pool("look", "tight")[tight[0]], "no_path"]], []))
        self.assertEqual({tuple(k) for k in z["run"]} & {*unused.left()}, set())                # from now on they are used
        self.assertEqual([*trial10.pool("look", "tight")], tight)                               # and the order of the draw is what it was, in this round and in the last one
        self.assertEqual({*trial9.pool("second")}, before)
        self.assertEqual({*unused.last()}, {tuple(k) for k in z["run"]})
        name = lambda k: f"{k[0]} {k[1]}"
        for k in z["run"]:
            self.assertEqual(z["room_mm"][name(k)]["simple"] < 10, z["group"][name(k)] == "tight")
        with self.assertRaisesRegex(ValueError, "one draw"):
            trial10.choose("look", "plans")

    def test_too_few_tight_requests(self):
        for count, supply in ((24, "go"), (23, "ask"), (8, "ask"), (7, "not shown")):
            with self.subTest(count):
                trial10.file("look").unlink(missing_ok=True)
                z = self.chosen(room=lambda k, n: 5. if n < count else 20.)
                self.assertEqual((z["supply"], Counter(z["group"].values())["tight"], z.get("state")), (supply, count, "not shown" if supply == "not shown" else None))
                if supply == "go":
                    self.assertEqual(len([*trial10.jobs("look")]), 4 * (count + 24))
                    continue
                with self.assertRaisesRegex(ValueError, f"{count} tight requests: .*ask the lead before a run"):
                    [*trial10.jobs("look")]
                trial10.lead("look", "run them")
                if supply == "ask":
                    self.assertEqual(len([*trial10.jobs("look")]), 4 * (count + 24))
                else:
                    with self.assertRaisesRegex(ValueError, "NOT SHOWN"):
                        [*trial10.jobs("look")]

    def test_plans_of_another_kind_are_refused(self):
        self.open()
        good = self.planned()
        other, robots = copy.deepcopy(good), copy.deepcopy(good)
        other[3]["params"]["arm"]["options"]["sight"]["second"] = True
        robots[0]["params"]["robots"]["drawn"]["hand"] = "broad"
        two, broke = [*good[:-1], dict(good[-1], commit="d")], [*good[:-1], dict(good[-1], status="error", record=None)]
        self.given(other=other, robots=robots, two=two, broke=broke, none=[])
        for name, what in (("other", "another arm"), ("robots", "another robot"), ("two", "2 commits"), ("broke", "Planning broke"), ("none", "0 commits")):
            with self.assertRaisesRegex(ValueError, what):
                trial10.choose("look", name)
        self.assertFalse(trial10.file("look").exists())


class List(Fake):
    def test_216_jobs(self):
        z = self.chosen()
        jobs = [*trial10.jobs("look")]
        robot, arm = (lambda p: "drawn" if "wrist" in p else "simple"), (lambda p: next(k for k in trial10.ARMS if plain(p["options"]) == arms(k)["options"]))
        self.assertEqual(Counter((robot(p), arm(p)) for p in jobs), {(r, k): 54 for r in ("drawn", "simple") for k in ("r8", "look")})
        self.assertEqual(sum(len(p["conditions"]) for p in jobs), 2 * 486)
        for p in jobs:
            self.assertEqual(p["conditions"], ["none", "firstbuild", "firstbuild-turned"] if robot(p) == "drawn" else ["none", "mid", "firstbuild", "firstbuild-high", "mid-turned", "firstbuild-turned"])
            self.assertEqual({k: p[k] for k in p if k not in ("set", "index", "conditions", "options", "planner", "body", "hand", "wrist")}, dict(controller="camera", contacts="all"))
            self.assertEqual(plain({k: p[k] for k in ("body", "hand", "wrist") if k in p}), plain(trial10.ROBOTS[robot(p)]))
            self.assertEqual(plain(p["planner"]), arms("r8")["planner"])
        self.assertEqual({(p["set"], p["index"]) for p in jobs}, {tuple(k) for k in z["run"]})
        self.assertEqual(len({trial10.text(p) for p in jobs}), 216)

    def test_who_runs_through_what(self):
        from bodies import trial
        from score import run
        with mock.patch.object(trial, "one", lambda p: ("trial", p)), mock.patch.object(run, "one", lambda p: ("run", p)):
            self.assertEqual([trial10.one(p)[0] for p in (dict(wrist={}), dict(x=1))], ["trial", "run"])

    def test_no_list_without_a_draw(self):
        with self.assertRaisesRegex(ValueError, "choose look BATCH"):
            [*trial10.jobs("look")]


class Read(Fake):
    """Every run is delivered without a press unless ``change`` says something else. Requests are counted within their group: n is 0 to 29 for tight, 0 to 23 for wide."""

    def setUp(self):
        super().setUp()
        self.z = self.chosen()
        self.patch(mock.patch("score.why.first", lambda r: (0., [(1., 0, "something")])))

    def ran(self, change=lambda group, n, robot, arm, c: None, status=lambda group, n, robot, arm: "done", tries=2, **more):
        out = []
        for j, p in enumerate(plain([*trial10.jobs("look")])):
            robot, arm = "drawn" if "wrist" in p else "simple", next(k for k in trial10.ARMS if p["options"] == arms(k)["options"])
            n, name, runs = self.z["run"].index([p["set"], p["index"]]), f"{p['set']} {p['index']}", []
            group, n = ("tight", n) if n < 30 else ("wide", n - 30)
            for c in p["conditions"]:
                q = dict(dict(ok=True, press=1., broke=None, refusal=None, given=1, study=False, stepper="c", anew=[]), **(change(group, n, robot, arm, c) or {}))
                m = dict(end_s=40., broke=q["broke"], press=dict(peak_N=q["press"], push_N=1., phase="Land", thing="table"), step_max_ms=900., frames=dict(planned=1, exposed=[3.], given=q["given"]), sight=[dict(t=3.)],
                         controller=dict(anew=dict(hands=[dict(hand=h) for h in q["anew"]])) if q["anew"] else None)
                runs.append(dict(condition=dict(name=c), delivered_with_touch=q["ok"], executed=q["refusal"] is None, refusal=q["refusal"], cause="" if q["ok"] else "slip", hashes=dict(path=f"{robot} {name}", final="f"), stepper=q["stepper"],
                                 request=dict(task=self.z["task"][name], familiar=False, study=q["study"]), metrics=m))
            s = status(group, n, robot, arm)
            out.append(dict(dict(params=p, job=j, status=s, commit="c" * 40, attempt=tries if s != "done" else 1, entry="plant.trial10:one", record=dict(runs=runs) if s == "done" else None), **more))
        return out

    def lines(self, got):
        return mock.patch.object(trial10, "lines", lambda batch: iter(got))

    def bars(self, *a, **k):
        """{bar: met}, and everything that the reader prints"""
        with self.lines(self.ran(*a, **k)):
            z, _ = trial10.rows("look", "x")
            said = self.say(trial10.read, "look", "x")
        got = {k: good for k, good, _ in trial10.judge(z, self.z["group"])}
        self.assertEqual(("look: STAYS" in said, "look: OUT" in said), (all(got.values()), not all(got.values())))
        for k, good in got.items():
            self.assertIn(f"  {k} {'met' if good else 'MISSED'}: ", said)
        return got, said

    def missed(self, *a, **k):
        return [k for k, good in self.bars(*a, **k)[0].items() if not good]

    @staticmethod
    def runs(group, arm, *some, **what):
        """These runs, each (request, robot, condition), of one arm. Without another word: not delivered"""
        return lambda g, n, robot, k, c: (what or dict(ok=False)) if g == group and k == arm and (n, robot, c) in some else None

    @staticmethod
    def all(*given):
        return lambda *a: {k: v for f in given for k, v in (f(*a) or {}).items()} or None

    WON = [(n, "simple", "mid") for n in range(5)] + [(n, "drawn", "firstbuild") for n in range(3)]      # 5 requests, 8 runs, on both robots

    def test_gain_at_its_edge(self):
        self.assertEqual(self.missed(), ["GAIN"])                                               # a step that changes no run has no gain
        self.assertEqual(self.missed(self.runs("tight", "r8", *self.WON)), [])
        self.assertEqual(self.missed(self.runs("tight", "r8", *self.WON[:-1])), ["GAIN"])        # 7 runs
        four = [(n, r, c) for n in range(4) for r in trial10.ROBOTS for c in ("none", "firstbuild", "firstbuild-turned")]
        self.assertEqual(self.missed(self.runs("tight", "r8", *four)), ["GAIN"])                 # 24 runs, but 4 requests
        self.assertEqual(self.missed(self.runs("wide", "r8", *self.WON)), ["GAIN"])              # what is won elsewhere does not count here
        lost = self.runs("tight", "look", (9, "simple", "none"))
        self.assertEqual(self.missed(self.all(self.runs("tight", "r8", *self.WON, (5, "drawn", "none"), (5, "drawn", "firstbuild")), lost)), [])       # 6 less 1 requests, 10 less 1 runs
        self.assertEqual(self.missed(self.all(self.runs("tight", "r8", *self.WON, (0, "drawn", "none")), lost)), ["GAIN"])                              # 5 less 1
        same_ = self.runs("tight", "look", (0, "simple", "none"))                                # won and lost on one request: the runs of both robots count together
        met, said = self.bars(self.all(self.runs("tight", "r8", *self.WON, (4, "drawn", "none")), same_))
        self.assertEqual(met["GAIN"], True)
        self.assertIn("tight, 30 requests: 5 better and 0 worse, +5 where +5 is asked for; 9 runs won and 1 lost, +8 where +8 is asked for", said)

    def test_no_harm_at_its_edge(self):
        won = self.runs("tight", "r8", *self.WON)
        some = [(0, "simple", "mid-turned"), (1, "drawn", "firstbuild"), (2, "simple", "none"), (2, "drawn", "none")]
        self.assertEqual(self.missed(self.all(won, self.runs("wide", "look", *some[:3]))), [])
        met, said = self.bars(self.all(won, self.runs("wide", "look", *some)))
        self.assertEqual([k for k, v in met.items() if not v], ["NO HARM"])
        self.assertIn("wide, 24 requests: -4 runs where -3 is allowed", said)
        self.assertEqual(self.missed(self.all(won, self.runs("wide", "look", *some), self.runs("wide", "r8", (7, "simple", "mid")))), [])              # one won elsewhere
        self.assertEqual(self.missed(self.all(self.runs("tight", "r8", *self.WON, (6, "simple", "none"), (7, "simple", "none"), (6, "simple", "mid"), (7, "simple", "mid")), self.runs("tight", "look", *[(20, "simple", c) for c in ("none", "mid", "firstbuild", "firstbuild-high")]))), [])

    def test_presses_at_their_edge(self):
        won, hard = self.runs("tight", "r8", *self.WON), lambda group, arm, count, mm=10.1, c="none", **more: self.runs(group, arm, *[(n, "simple", c) for n in range(10, 10 + count)], press=mm, **more)
        for group in trial10.GROUPS:
            self.assertEqual(self.missed(self.all(won, hard(group, "look", 4))), [], group)
            self.assertEqual(self.missed(self.all(won, hard(group, "look", 5))), ["PRESSES"], group)
        self.assertEqual(self.missed(self.all(won, hard("tight", "look", 3), hard("wide", "look", 2, c="firstbuild-turned"))), ["PRESSES"])              # both groups and every condition together
        self.assertEqual(self.missed(self.all(won, hard("wide", "look", 5, 10.))), [])           # 10.0 N is not above 10
        self.assertEqual(self.missed(self.all(won, hard("wide", "look", 6), hard("wide", "r8", 2, c="mid"))), [])
        met, said = self.bars(self.all(won, hard("tight", "look", 9, ok=False), hard("tight", "r8", 9, ok=False)))
        self.assertTrue(met["PRESSES"])                                                         # only what is delivered
        new = self.runs("tight", "look", *self.WON[:5], press=12.5)
        met, said = self.bars(self.all(won, new))
        self.assertFalse(met["PRESSES"])                                                        # a run that is newly delivered counts like every other one
        self.assertIn("newly delivered runs above 10 N: 5 of 8", said)
        self.assertIn("+5. By the other wording of the judge, which decides nothing: +0 among the runs that both deliver, +4 allowed, and 5 of 8 newly delivered ones", said)
        self.assertRegex(said, r"above 12 N: delivered both robots 0 -> 5 of 486")
        self.assertRegex(said, r"above 15 N: delivered both robots 0 -> 0 of 486")

    def test_every_moved_camera_has_the_turned_one_beside_it_and_each_robot_stands_apart(self):
        met, said = self.bars(self.all(self.runs("tight", "r8", *self.WON, (8, "simple", "firstbuild-turned")), self.runs("wide", "look", (3, "simple", "mid-turned"), anew=["b"])))
        self.assertIn("both robots 261 -> 270 of 270 (no errors 60 -> 60 of 60, moved camera 112 -> 120 of 120, turned camera 89 -> 90 of 90)", said)
        self.assertIn("drawn 87 -> 90 of 90 (no errors 30 -> 30 of 30, moved camera 27 -> 30 of 30, turned camera 30 -> 30 of 30)", said)
        self.assertIn("simple 174 -> 180 of 180", said)
        for x in ("hand-overs alone: ", "racks alone: ", "without racks: ", "blocks alone: ", "the part that is new since round 9 (Anew) reckoned in 1 of 486 runs of look", "where a look is charged 2,000", "Requests that nobody had run before",
                  "the program that ran is the one that was planned before the draw in 972 of 972 runs", "broken programs: 0 runs", "above 8 N", *trial10.words()):
            self.assertIn(x, said)
        self.assertIn("won  simple", said)

    def test_a_job_without_a_result_counts_against_look(self):
        won = self.runs("tight", "r8", *self.WON)
        lost = lambda *who: (lambda *a: "timeout" if a == who else "done")
        met, said = self.bars(won, lost("wide", 3, "drawn", "look"))
        self.assertTrue(met["NO HARM"])                                                         # three runs, where three are allowed
        self.assertIn("counted against look: 3 runs; look drawn", said)
        self.assertEqual(self.missed(won, lost("wide", 3, "simple", "look")), ["NO HARM"])
        self.assertEqual(self.missed(self.all(won, self.runs("tight", "r8", (0, "simple", "none"))), lost("tight", 0, "simple", "r8")), ["GAIN"])       # the job of candidate 8 counts as delivered
        press = self.runs("wide", "r8", *[(n, "simple", "none") for n in range(3)], press=12.)
        more = self.runs("wide", "look", *[(n, "simple", "mid") for n in range(1, 8)], press=12.)
        self.assertEqual(self.missed(self.all(won, press, more)), [])
        self.assertIn("PRESSES", self.missed(self.all(won, press, more), lost("wide", 0, "simple", "look")))          # 7 against 3 - 1: what candidate 8 pressed there is left out
        with self.lines(self.ran(status=lost("wide", 3, "simple", "look"), tries=1)), self.assertRaisesRegex(ValueError, "after one try: simple look .*simq retry"):
            trial10.rows("look", "x")

    def test_a_broken_program_is_a_failure_of_its_side_and_is_named(self):
        broke = lambda arm: self.runs("tight", arm, *self.WON, ok=False, broke="ValueError")
        met, said = self.bars(broke("r8"))
        self.assertTrue(met["GAIN"])
        self.assertIn("broken programs: 8 runs; candidate 8 drawn", said)
        self.assertRegex(said.split("once more as if")[1], "GAIN MISSED")                        # and then the bars once more, which decide nothing
        self.assertIn("look: STAYS", said)
        self.assertEqual(self.missed(broke("look")), ["GAIN"])

    def test_what_is_no_score_is_refused(self):
        first = lambda **what: lambda group, n, robot, arm, c: what if (group, n, robot, arm, c) == ("tight", 0, "simple", "look", "mid") else None
        for change, why in ((first(given=3), "1 frames exposed, 3 given"), (first(study=True), "is a study"), (first(stepper="python"), "stepper python")):
            with self.lines(self.ran(change)), self.assertRaisesRegex(ValueError, why):
                trial10.rows("look", "x")
        with self.lines(self.ran(entry="score.run:one")), self.assertRaisesRegex(ValueError, "ran as score.run:one"):
            trial10.rows("look", "x")
        good = self.ran()
        other = copy.deepcopy(good)
        other[7]["params"]["options"]["feel"]["beside"] = .02
        more = [*good, dict(good[0], params=dict(good[0]["params"], index=9999))]
        for got, why in (([*good[:-1], dict(good[-1], commit="d" * 40)], "more than one commit"), (other, "other parameters"), (more, "not in the list"), (good[:-1], "not finished: 1 of 216")):
            with self.lines(got), self.assertRaisesRegex(ValueError, why):
                trial10.rows("look", "x")

    def test_the_outcome_is_written_once(self):
        with self.lines(self.ran(self.runs("tight", "r8", *self.WON))):
            self.say(trial10.read, "look", "x", "write")
            z = trial10.known("look")
            with self.assertRaisesRegex(ValueError, "written already"):
                self.say(trial10.read, "look", "x", "write")
        self.assertEqual((z["state"], z["batch"], z["commit"], len(z["run"]), len(z["won"]), z["lost"]), ("stays", "x", "c" * 40, 54, 8, []))
        self.assertTrue(all(x.startswith("met: ") for x in z["bars"].values()))
        self.assertEqual((z["counts"]["tight drawn firstbuild"], z["counts"]["wide simple mid"]), (dict(runs=30, delivered=[27, 30], above_10N=[0, 0]), dict(runs=24, delivered=[24, 24], above_10N=[0, 0])))
        trial10.note("look", "one", "more")
        self.assertEqual(trial10.known("look")["notes"], ["one more"])


class Before(Fake):
    """Bar D on made-up lists: three requests on each robot, all hand-overs, and one of the step."""

    def check(self, state=lambda what, n, c: "f", tasks="handoff", six=0, commit=lambda what: "c", moved=lambda n: True, given=1):
        arm, now = plain(candidate8.ARMS["r8"]), {}
        for what, some in dict(simple=(0, 1, 2), drawn=(3, 4, 5), step=(6,)).items():
            now[what] = [("stored", dict(set="dev150", index=n), dict(set="dev150", index=n, conditions=["none", "firstbuild"], **arm)) for n in some]
        kind, of = (lambda n: tasks if isinstance(tasks, str) else tasks[n]), lambda n: "simple" if n < 3 else "drawn" if n < 6 else "step"
        run = lambda n, c, f: dict(request=dict(task=kind(n), study=False), condition=dict(name=c), executed=moved(n), delivered_with_touch=True, hashes=dict(final=f), metrics=dict(frames=dict(planned=1, exposed=[3.], given=given), sight=[{}]))

        def runs(batch, want):
            return {(p["set"], p["index"], c): run(p["index"], c, "f" if batch == "stored" else state(of(p["index"]), p["index"], c)) for p in want for c in ("none", "firstbuild")}

        def lines(batch):
            what = dict(s="simple", d="drawn", t="step").get(batch)
            return iter([dict(params=p, entry="bodies.trial:one" if what == "drawn" else "score.run:one", status="done", commit=commit(what), record=dict(runs=[run(p["index"], c, "f") for c in p["conditions"]])) for *_, p in now[what]] if what else [dict(commit=commit("off"))])
        with mock.patch.object(trial10, "same", lambda what: now[what]), mock.patch.object(trial10, "lines", lines), mock.patch.object(trial10.same8, "runs", runs), mock.patch.object(trial10.same8, "check", lambda *a: six), \
                mock.patch.object(trial10, "stored", lambda name: {("dev150", n): ({}, kind(n), True) for n in range(7)}):
            code = []
            said = self.say(lambda: code.append(trial10.check("s", "d", "t", "o", "write")))
        return code[0], said, trial10.known("before")

    def test_met_and_missed(self):
        code, said, z = self.check()
        self.assertEqual((code, z["met"], z["runs"], z["equal"], z["moved"], len(z["handovers_that_moved"]), z["frames_checked"], z["with_sight"], z["step_as_the_judge_ran_it"]["equal"]), (0, True, 12, 12, 12, 6, 12, 12, 2))
        self.assertIn(trial10.PLAN["bar_D"] + "\n  met", said)
        for more in (dict(state=lambda what, n, c: "g" if (n, c) == (4, "none") else "f"), dict(tasks=["handoff"] * 3 + ["cup"] * 4), dict(moved=lambda n: n < 3), dict(six=1), dict(commit=lambda what: str(what))):
            code, said, z = self.check(**more)
            self.assertEqual((code, z["met"]), (1, False), more.keys())
            self.assertIn("\n  MISSED", said)
        code, said, z = self.check(state=lambda what, n, c: "g" if what == "step" else "f")      # another step than the one of the judge is told, and is no part of the bar
        self.assertEqual((code, z["met"], z["step_as_the_judge_ran_it"]["equal"]), (1, True, 0))
        with self.assertRaisesRegex(ValueError, "frames exposed"):
            self.check(given=3)

    def test_trace_and_answers_outlive_a_second_check(self):
        self.check()
        trial10.added("before", "traced", ["an", "agent", "read", "it"])
        trial10.lead("before", "yes to both")
        trial10.shut("look")
        z = self.check()[2]
        self.assertEqual((z["traced"], z["lead"], z["met"]), ("an agent read it", "yes to both", True))
        trial10.shut("look")

    def test_the_file_of_the_tree(self):
        """Whatever plant/jobs/r10 has by now: nothing is drawn while one of the three is missing."""
        folder = Path(trial10.__file__).resolve().parent / "jobs" / "r10"
        with mock.patch.object(unused, "LAST", folder):
            if trial10.file("look").exists():
                trial10.shut("look")


class Outcome(unittest.TestCase):
    """What was read once, by its file: nothing is counted again here."""

    def test_the_form_is_out_by_its_presses_and_no_candidate_has_it(self):
        z, n = trial10.known("look"), trial10.PLAN["numbers"]
        self.assertEqual((z["state"], z["batch"], len(z["run"]), z["supply"], {k: x.split(":")[0] for k, x in z["bars"].items()}), ("out", "r10-look", 54, "go", {"GAIN": "met", "NO HARM": "met", "PRESSES": "MISSED"}))
        total = lambda key, which: [sum(x[key][i] for c, x in z["counts"].items() if which(c)) for i in (0, 1)]
        tight, wide, turned, drawn = (lambda c: c.startswith("tight")), (lambda c: c.startswith("wide")), (lambda c: c.endswith("turned")), (lambda c: " drawn " in c)
        self.assertEqual([sum(x["runs"] for c, x in z["counts"].items() if f(c)) for f in (tight, wide, turned, drawn)], [270, 216, 162, 162])
        self.assertEqual([total("delivered", f) for f in (tight, wide, turned, drawn)], [[225, 234], [215, 215], [143, 148], [135, 138]])
        was, now = total("above_10N", lambda c: True)
        self.assertEqual(((was, now), total("above_10N", turned), total("above_10N", drawn)), ((8, 14), [3, 5], [0, 0]))
        self.assertGreater(now, was + n["press"])
        self.assertEqual((len(z["won"]), len(z["lost"])), (12, 3))
        self.assertEqual(candidate8.OPTIONS["sight"], dict(skip=["shelf"]))
        for x in (" ".join(fitted.__doc__.split()), " ".join(trial10.__doc__.split())):
            self.assertIn("no fourth form", x)

    def test_every_changed_run_is_in_the_notes(self):
        z = trial10.known("look")
        runs = z["notes"][0]
        for _, name, index, _ in z["won"] + z["lost"]:
            self.assertRegex(runs, rf"\b{name} {index}\b")
        for _, name, index, _ in z["newly_above_10N"] + z["no_longer_above_10N"]:
            self.assertRegex(z["notes"][1], rf"\b{name} {index}\b")

    def test_the_second_look_is_said_beside_the_counts(self):
        """Order of the lead (plant/jobs/r10/before.json): where the counts stand, it stands that one hand had this form before."""
        z = trial10.known("look")
        log = [x for x in map(json.loads, (Path(trial10.__file__).resolve().parents[1] / "attempts.jsonl").read_text().splitlines()) if x["idea"].startswith("round 10: the one trial of look")]
        self.assertEqual(len(log), 1)
        for x in (fitted.__doc__, trial10.__doc__, log[0]["different"], " ".join(z["notes"])):
            x = " ".join(x.split())
            self.assertIn("a second look at the second form", x)
            self.assertIn("which its", x)
            self.assertIn("it doesn't undo that result", x)
            self.assertIn("423 of", x)
        self.assertEqual(9 * sum(t != "handoff" for t in z["task"].values()), 423)              # nine runs of each request
        self.assertIn(f"planning alone, {z['planned']} requests", log[0]["batch"])

    def test_its_requests_are_used_now(self):
        self.assertFalse({tuple(k) for k in trial10.known("look")["run"]} & {*unused.left()})


if __name__ == "__main__":
    unittest.main()
