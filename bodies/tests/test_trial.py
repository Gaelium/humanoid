"""The scored comparison: job lists, the entry on other bodies, the count request by request. Nothing here moves a robot."""
import contextlib
import copy
import io
import json
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest import mock
from unittest.mock import patch

import numpy as np

import bodies
from bodies import model, table, trial
from plant import candidate
from score import controllers, sets
from tests.test_score_verdict import run as judged


def record(body, index, won, **other):
    return dict(dict(body=body, hand="broad", controller="known", stepper="c", executed=True, metrics={}, options={}, condition=dict(name="mid"), delivered_with_touch=won,
                     request=dict(set="dev150", index=index, familiar=index < 2, salt="s", seed=index)), **other)


class Comparison(unittest.TestCase):
    def test_job_lists_ask_what_base02_asked(self):
        base = json.loads((model.DATA.parents[1] / "score/results/base02.json").read_text())
        asked = {(r["controller"], r["condition"], r["rooms"]): r["n"] for r in base["table"]}
        familiar = [sets.request("dev150", k)["familiar"] for k in range(150)]
        self.assertEqual({p.stem for p in (model.DATA / "jobs").iterdir()}, {f"cmp_{b}" for b in trial.LISTS})
        for body in trial.LISTS:
            text = (model.DATA / "jobs" / f"cmp_{body}.jsonl").read_text()
            rows = [json.loads(x) for x in text.splitlines()]
            self.assertEqual(rows, trial.jobs(body), "run python -m bodies.trial jobs")
            bodies.settings(body, "broad")
            mine = {}
            for r in rows:
                self.assertEqual(set(r), {"body", "conditions", "controller", "index", "set"})
                for c in r["conditions"]:
                    key = r["controller"], c, "familiar" if familiar[r["index"]] else "unfamiliar"
                    mine[key] = mine.get(key, 0) + 1
            self.assertEqual(mine, {k: v for k, v in asked.items() if k[2] in ("familiar", "unfamiliar")})

    def test_pairs(self):
        base = [record("outboard155", k, w) for k, w in enumerate((1, 1, 0, 0))]
        other = [record("aharobot", k, w) for k, w in enumerate((1, 0, 1, 0, 1))]
        self.assertEqual(trial.paired(base, other), {
            ("aharobot", "known", "mid", "familiar"): {"n": 2, "both": 1, "only outboard155": 1},
            ("aharobot", "known", "mid", "unfamiliar"): {"n": 2, "only this body": 1, "neither": 1, "not in base": 1}})
        for wrong in (record("aharobot", 0, 1, stepper="python"), record("aharobot", 0, 1, options=dict(feel=True))):
            with self.assertRaises(ValueError):
                trial.paired(base, [wrong])
        same = dict(options=dict(feel=dict(net=True), planner=dict(roomy=True)))            # with options, if they are the same on both sides
        self.assertEqual(trial.paired([record("outboard155", 0, 1, **same)], [record("aharobot", 0, 0, **same)]), {("aharobot", "known", "mid", "familiar"): {"n": 1, "only outboard155": 1}})
        with self.assertRaisesRegex(ValueError, "other options"):
            trial.paired([record("outboard155", 0, 1, **same)], [record("aharobot", 0, 0, options=dict(same["options"], planner=dict(roomy=True, wide=True)))])
        moved = record("aharobot", 0, 1)
        moved["request"]["salt"] = "t"
        with self.assertRaises(ValueError):
            trial.paired(base, [moved])
        with self.assertRaises(ValueError):
            trial.paired(other, base)

    def test_both_sides_by_one_rule_for_hard_hits(self):
        """Runs that are the same on both sides, one of them with a hit of 621 N. No difference may come from one side having no list of hits."""
        hit = dict(kind="room", part="aupper", thing="side_return", phase="Reach", start=4.9, end=4.91, pressed_ms=2.5, looks=1, peak_N=621., Ns=1.2, counted=False)

        def side(body, *hits):
            made = [judged(**({} if n is None else dict(hits=[hit] * n))) for n in hits]
            return [dict(r, body=body, request=dict(r["request"], index=k, salt="s", seed=k)) for k, r in enumerate(made)]
        old, key = dict(n=2, both=2), ("aharobot", "known", "none", "familiar")
        for base, other, want, words in (((1, 0), (1, 0), dict(n=2, both=1, neither=1), "count on every side: they took 2 of 4"), ((1, 0), (None, None), old, "HARD HITS NOT COUNTED: 2 of 4"),
                                         ((None, None), (1, 0), old, "HARD HITS NOT COUNTED: 2 of 4"), ((1, 0), (1, None), old, "HARD HITS NOT COUNTED: 1 of 4"),
                                         ((1, 0, None), (1, 0), dict(n=2, both=1, neither=1), "count on every side: they took 2 of 4")):        # a run that the other side lacks decides nothing
            a, b = side("outboard155", *base), side("aharobot", *other)
            self.assertEqual(trial.paired(a, b), {key: want}, (base, other))
            a, (b, c), rule = trial.one_rule(a, [b, side("xlerobot", 0, 0)])
            self.assertIn(words.rsplit(" of ")[0], rule)
            self.assertEqual([len(x) for x in (a, b, c)], [len(base), len(other), 2])
            self.assertEqual(trial.paired(a, b), {key: want})


class Round4(unittest.TestCase):
    """The candidate of package 3 on another body: taken from where it is defined, let through on two bodies, and scored."""

    def test_the_jobs_are_those_of_the_candidate(self):
        ours = [j for j in candidate.jobs("dev150") if j["controller"] == "known"]
        self.assertEqual(len(ours), 150)
        for body in trial.SWITCHED:
            theirs = trial.round4(body)
            self.assertEqual([dict(j, conditions=0) for j in ours], [{k: v for k, v in dict(j, conditions=0).items() if k != "body"} for j in theirs])
            self.assertEqual({(j["body"], *j["conditions"]) for j in theirs}, {(body, *trial.CONDITIONS)})
            self.assertEqual((theirs[0]["planner"], theirs[0]["options"]), (candidate.PLANNER["known"], candidate.OPTIONS))
            for j in theirs:
                trial.allowed(j)
        self.assertEqual(set(candidate.PLANNER["known"]), set(trial.SWITCHES))
        with mock.patch.dict(candidate.PLANNER["known"], land=9.):         # no copy anywhere: what changes there changes here
            self.assertEqual(trial.round4("aharobot")[0]["planner"]["land"], 9.)

    def test_a_switch_that_nobody_looked_at_stops_the_job(self):
        """Raised inside the planner it would count as a failure of the body in every condition."""
        for body, controller, planner in (("xlerobot", "known", dict(roomy=True)), ("aharobot_66hz", "known", dict(wide=True)), ("aharobot", "camera", dict(roomy=True)),
                                          ("aharobot", "known", dict(roomy=True, extra=.01))):
            with self.assertRaisesRegex(ValueError, "Planner switches"):
                trial.one(dict(set="dev150", index=0, controller=controller, conditions=["none"], body=body, planner=planner))
        trial.allowed(dict(controller="camera", planner=candidate.PLANNER["camera"]))      # outboard155 stays as package 2 has it
        trial.allowed(dict(controller="camera", body="aharobot"))
        trial.allowed(dict(controller="camera", body="outboard155_flat", planner=candidate.PLANNER["camera"]))     # its arm is that of outboard155

    def test_a_run_with_every_switch(self):
        before = dict(controllers.WHERE)
        p = dict(trial.round4("aharobot")[31], conditions=["none"])
        r, = table.runs([json.dumps(trial.one(p))])
        self.assertEqual((r["body"], r["executed"], r["stepper"], r["metrics"]["closed"], r["metrics"]["fast"], r["metrics"].get("broke")), ("aharobot", True, "c", "closed process", "c", None))
        self.assertEqual(r["options"], dict(candidate.OPTIONS, planner=candidate.PLANNER["known"]))
        for key in ("roomy", "ample", "edge", "land_s"):
            self.assertTrue(r["metrics"][key], key)
        self.assertLess(r["metrics"]["body"]["load"]["ratio"], 1.)
        self.assertTrue(all(r["metrics"]["controller"][k] for k in ("feel", "centre", "gentle", "guard")))
        self.assertEqual(controllers.WHERE, before)


class Design(unittest.TestCase):
    """The robot as its drawings say, by one word."""

    def test_the_word_is_spelled_out(self):
        p = trial.designed(dict(design="drawn", index=3))
        self.assertEqual(p, dict(index=3, body="outboard155", hand="cad_pair", wrist=dict(mass="drawn", plan=True, cell="honest")))
        self.assertEqual(trial.designed(dict(index=3, hand="broad")), dict(index=3, hand="broad"))
        for wrong in (dict(design="best"), dict(design="drawn", hand="broad"), dict(design="drawn", wrist={}), dict(design="drawn", body="outboard155")):
            with self.assertRaisesRegex(ValueError, "stands alone"):
                trial.one(dict(wrong, set="dev150", index=0, controller="known", conditions=["none"]))
        told = bodies.settings(p["body"], p["hand"], p["wrist"]["mass"])
        self.assertEqual(set(told), {"variant", "closing", "wrist_case"})

    def test_its_lists_are_those_of_the_candidate(self):
        jobs = trial.design()
        robot = bodies.DESIGNS["drawn"]
        self.assertEqual(jobs, [dict(j, conditions=["none", "firstbuild"], **robot) for j in candidate.jobs("dev150", indices=range(60))])

    def test_a_job_that_died_counts_against_the_robot_that_it_was_for(self):
        """score.table knows only the parameters of such a job."""
        from score import table as counts
        for j in (trial.design()[0], next(trial.fresh("design"))):
            r = counts.failed(dict(params=j, status="error", error=""))[0]
            self.assertEqual((r["body"], r["hand"], r["options"]["wrist"], r["delivered_with_touch"]), ("outboard155", "cad_pair", bodies.DESIGNS["drawn"]["wrist"], False))

    def test_what_is_left_out_stands_under_the_counts(self):
        """Whichever command prints them, once and below everything else. A list without the drawn wrist says nothing of it."""
        from score import table as counts
        run = lambda **options: dict(options=options)
        self.assertEqual(counts.left_out([run(), run(wrist=dict(cell="honest"))]), [])
        said = counts.left_out([run(), run(wrist=dict(mass="drawn", plan=True))])
        self.assertIn("1 runs with the drawn wrist", said[0])
        self.assertEqual(len(said), 1 + len(bodies.LEFT_OUT))

        def printed(main, *a):
            out = io.StringIO()
            with patch("sys.argv", ["x", *map(str, a)]), contextlib.redirect_stdout(out):
                main()
            return out.getvalue()
        drawn = trial.design()[0]                                               # jobs that died are enough: they count as failures of their robot
        common = {k: v for k, v in drawn.items() if k not in ("wrist", "hand")}
        with tempfile.TemporaryDirectory() as tmp:
            for name, jobs, n in (("mixed", [common, drawn], 2), ("study", [dict(common, study=True), dict(drawn, study=True)], 2), ("plain", [common], 0), ("neither", [common, dict(common, study=True)], 0)):
                with self.subTest(name):
                    file, data = Path(tmp) / name, Path(tmp) / f"{name}.json"
                    file.write_text("".join(json.dumps(dict(batch="x", job=i, params=p, status="error", error="died")) + "\n" for i, p in enumerate(jobs)))
                    text = printed(counts.main, file, "--allow", "study", "--out", data)
                    self.assertEqual(printed(trial.main, "table", file), text)
                    self.assertEqual(printed(trial.main, "table", file, "--out", Path(tmp) / "again"), text)
                    self.assertEqual((Path(tmp) / "again").read_bytes(), data.read_bytes())
                    self.assertEqual(text.count("LEFT OUT"), bool(n))
                    self.assertEqual(json.loads(data.read_text()).get("left_out"), [said[0].replace("1 runs", f"{n} runs"), *said[1:]] if n else None)
                    if n:
                        self.assertTrue(text.endswith("\n\n" + "\n".join(json.loads(data.read_text())["left_out"]) + "\n"), text[-300:])

    def test_the_draw_follows_its_rule(self):
        """Two of each task, one in either kind of room where both are left, none that was used, and the same again."""
        none = dict(homesthree=[], homesfour=[], homesfive=[])
        first = trial.drawn(none)
        self.assertEqual((len(first), len(set(first)), first), (30, 30, trial.drawn(none)))
        asked = [sets.request(*x) for x in first]
        self.assertEqual({(q["task"], q["familiar"]) for q in asked}, {(q["task"], home) for q in asked for home in (True, False)})
        self.assertTrue(all(q["index"] >= 60 for q in asked if q["set"] == "homesthree"))
        gone = {k: [i for n, i in first if n == k] for k in none}
        self.assertEqual(set(trial.drawn(gone)) & set(first), set())
        from fable import g7
        away = {k: [r["index"] for r in g7.requests(["spoon"], ["room", "both"]) if r["block"] == k] for k in none}
        self.assertGreater(sum(map(len, away.values())), 20)
        again = trial.drawn(away)
        self.assertEqual([sets.request(*x)["familiar"] for x in again if sets.request(*x)["task"] == "spoon"], [True, True])

    def test_both_sides_get_the_same_requests(self):
        drawn, common = (list(trial.fresh(side)) for side in ("design", "common"))
        self.assertEqual((len(drawn), [dict(j, **bodies.DESIGNS["drawn"]) for j in common]), (60, drawn))
        gone = json.loads((model.DATA / trial.FRESH).read_text())["used"]
        self.assertFalse([j for j in drawn if j["index"] in gone[j["set"]]])
        self.assertEqual({(j["controller"], *j["conditions"]) for j in drawn}, {("known", "firstbuild"), ("camera", "firstbuild")})

    def test_another_draw_is_a_study_with_errors_of_its_own(self):
        own, p = sets.salt("dev150"), dict(set="dev150", index=0, controller="known", conditions=["none"])
        for wrong in (dict(draw=1), dict(draw=-1, study=True), dict(draw="1", study=True)):
            with self.assertRaisesRegex(ValueError, "says study"):
                trial.one(dict(p, **wrong))
        seen = []
        for n in (0, 1, 2):
            with trial.redrawn(dict(p, draw=n, study=True)):
                seen.append(sets.salt("dev150"))
        self.assertEqual((seen[0], len(set(seen)), sets.salt("dev150")), (own, 3, own))

    def test_what_a_job_names(self):
        job = dict(set="homesfour", index=3, more=[dict(block="homesfive", indices=[1, 2])], other=dict(set="dev150", index=9))
        self.assertEqual(sorted(trial.named(job, ("homesfour", "homesfive"))), [("homesfive", 1), ("homesfive", 2), ("homesfour", 3)])


class Switches(unittest.TestCase):
    """Planner switches (score/controllers.py) on another body: allowed on the flat one, whose arm is that of the reference body."""

    def test_the_other_arms_refuse_them(self):
        for body, options, think_s in (("xlerobot", dict(roomy=True), 0.), ("xlerobot", {}, 3.), ("aharobot", dict(tops=True), 0.), ("aharobot", {}, 3.), ("aharobot", dict(roomy=True), 3.)):
            with self.assertRaisesRegex(ValueError, f"No planner switches on {body}"):
                trial.answer(dict(design=body), {}, options, controllers._plan, think_s)
        with self.assertRaisesRegex(ValueError, "No planner switches"):         # nobody to ask
            trial.answer(dict(design="outboard155_flat"), {}, dict(roomy=True))

    def test_the_flat_body_is_planned_by_the_usual_planner_with_its_switches(self):
        """In the closed process too, and with the seconds that a switch of seeing took. They were lost there once, and every camera run of the list p3i-swaps0 broke off."""
        asked, room, seen = [], dict(item="cup"), dict(item="cup", side=1)

        def usual(case, room, options, think_s=0.):
            asked.append((case["design"], options, think_s))
            return controllers.Plan(refusal="no_route", believed=room, info=dict(fast="c"))
        closed = types.ModuleType("controllers")
        closed.Plan, closed._plan = controllers.Plan, usual
        closed.camera = lambda case, room, **options: closed._plan(case, seen, options, 2.5)
        closed.known = lambda case, room, **options: closed._plan(case, room, options)
        for name, options, believed, think_s in (("camera", dict(roomy=True), seen, 2.5), ("camera", {}, seen, 2.5), ("known", dict(edge=True), room, 0.)):
            closed._plan = usual
            with mock.patch.dict(sys.modules, controllers=closed):
                prog, refusal, back, info = trial._closed(name, (dict(design="outboard155_flat"), room), options)
            self.assertEqual((prog, refusal, back, info), (None, "no_route", believed, dict(fast="c", body={})))
            self.assertEqual(asked.pop(), ("outboard155_flat", options, think_s))


class Entry(unittest.TestCase):
    def test_a_refusal_is_a_failure_in_every_condition(self):
        before = controllers._plan, copy.copy(getattr(controllers, "WHERE", None))
        p = dict(set="dev150", index=0, controller="known", conditions=list(trial.CONDITIONS), body="xlerobot")
        runs = list(table.runs([json.dumps(trial.one(p))]))
        self.assertEqual([r["condition"]["name"] for r in runs], list(trial.CONDITIONS))
        for r in runs:
            self.assertEqual((r["body"], r["refusal"], r["executed"], r["delivered_with_touch"]), ("xlerobot", "heading_unreachable", False, False))
        self.assertEqual((controllers._plan, getattr(controllers, "WHERE", None)), before)

    def test_a_planned_run_of_the_five_axis_robot_is_scored(self):
        """The scorer looks into everything a controller holds. A counter in the arm once made it refuse the plans of this body."""
        p = dict(set="dev150", index=35, controller="known", conditions=["none"], body="xlerobot")
        r, = table.runs([json.dumps(trial.one(p))])
        self.assertEqual((r["refusal"], r["executed"], r["stepper"], r["metrics"].get("broke")), (None, True, "c", None))
        self.assertGreater(r["sim_s"], 0.)

    def test_the_switch_of_xlerobot_reaches_a_scored_run(self):
        p = dict(set="dev150", index=94, controller="known", conditions=["none"])
        both = [next(table.runs([json.dumps(trial.one(dict(p, body=b)))])) for b in ("xlerobot", "xlerobot_30hz")]
        self.assertEqual([(r["executed"], r["stepper"], r["refusal"]) for r in both], [(True, "c", None)] * 2)
        self.assertNotEqual(*(r["hashes"]["final"] for r in both))

    def test_every_body_sees_from_its_own_head(self):
        request = sets.request("dev150", 0)
        from robot import home_view
        post = home_view.calibration("right")
        for body in bodies.ROBOTS:
            with self.subTest(body=body), bodies.using(body):
                case = dict(controllers.brief(request, bodies.settings(body)), camera_mount="right")
                calibration, image = controllers.picture(case, request["room"], 1)
                own = model.SPEC[body]["fields"].get("eye_m")
                self.assertEqual(calibration.eye, tuple(own["value"]) if own else post.eye)
                self.assertEqual(calibration.look, post.look)
                self.assertGreater(np.mean(image > 0), .5)
        self.assertEqual(home_view.calibration("right"), post)


if __name__ == "__main__":
    unittest.main()
