"""The scored comparison: job lists, the entry on other bodies, the count request by request. Nothing here moves a robot."""
import copy
import json
import sys
import types
import unittest
from unittest.mock import patch

import numpy as np

import bodies
from bodies import model, table, trial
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


class Switches(unittest.TestCase):
    """Planner switches (score/controllers.py) on another body: allowed on the flat one, whose arm is that of the reference body."""

    def test_the_other_arms_refuse_them(self):
        for body in ("aharobot", "xlerobot"):
            for given in ((dict(roomy=True), None, 0.), ({}, None, 3.)):
                with self.assertRaisesRegex(ValueError, f"No planner switches on {body}"):
                    trial.answer(dict(design=body), {}, given[0], controllers._plan, given[2])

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
            with patch.dict(sys.modules, controllers=closed):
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
