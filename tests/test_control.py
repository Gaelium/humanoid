"""Package 3: the parts of the closed-loop controller, with as little physics as possible."""
from collections import Counter
import contextlib
import copy
import io
import json
from dataclasses import replace
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

import bodies
import control
from control import clear, core, eye, feel, roomy, see, sprung, wide
from fable import hardware, skills, skills_bimanual
import plant
from plant import attempts, camera, candidate, claimed, clear as scene
from rig import api, g7, play
from robot import depth, home_view
from score import conditions, controllers, leaks, looks, press, run, sets, table, way
from tests.test_score_verdict import run as made


def spoon():
    case = sets.request("homesone", 16)
    prog = controllers.known(controllers.brief(case, {}), case["room"]).prog
    prog.c = dict(prog.c, mode="E")
    return case, prog


def short(prog):
    """The same machine and room with a program of 2.8 s in which nothing moves."""
    from fable.program import Program
    out = Program(prog.c, prog.arms, prog.velocity, prog.at(0.)[1], primary="a")
    for name in ("Stand by", "Enter", "Grip", "Lift", "Place", "Release", "Settle"):
        out.add(name, .4, grip="a" if name in ("Grip", "Lift", "Place") else "")
    return out.finish()


class Arm(api.Kinematics):
    """Two pitch joints and a wrist that keeps the hand pointing down, 0.25 m links: no lift, no wrist cell."""

    def fk(self, q, base_x=0.):
        x = .25 * np.cos(q[0]) + .25 * np.cos(q[0] + q[1])
        z = .25 * np.sin(q[0]) + .25 * np.sin(q[0] + q[1]) - .15
        return np.array([x, 0., z]), np.array([[0., 0., 1.], [0., 1., 0.], [-1., 0., 0.]])

    def ik(self, p, R, near, base_x=0.):
        q = np.array(near, dtype=float)
        for _ in range(20):
            e = (np.asarray(p) - self.fk(q)[0])[[0, 2]]
            J = np.array([(self.fk(q + d)[0] - self.fk(q - d)[0])[[0, 2]] / 2e-5 for d in 1e-5 * np.eye(3)[:2]]).T
            q[:2] += np.linalg.solve(J, e)
        q[2] = -np.pi / 2 - q[0] - q[1]
        return q, True, 1.


class Bench:
    """Quasi-static arm pressed on a table: coarse, noisy, late joint loads with friction and gravity."""

    def __init__(self, table, noise=.02, step=.01, delay=2, seed=0):
        self.kin, self.table, self.noise, self.step, self.delay = {"a": Arm()}, table, noise, step, delay
        joints = tuple(api.Joint(n, "elbow", "rad", -3., 3., 2., 2.9, True) for n in ("shoulder", "elbow", "wrist"))
        self.spec = api.RobotSpec("bench", "mock", {"a": joints}, {"a": api.Jaw(.05, 20., .05)}, .025, .2)
        self.rng = np.random.default_rng(seed)
        self.q = self.late = None
        self.peak = 0.

    def read(self, goal, t):
        # The table stops the tip; what is left of the command is force through 12 N/mm of arm stiffness.
        p, R = self.kin["a"].fk(goal)
        tip = p[2] - feel.lowest(R)
        force = max(0., self.table - tip) * 12e3
        self.peak = max(self.peak, force)
        q = goal if force == 0. else self.kin["a"].ik(p + (0., 0., self.table - tip), R, goal)[0]
        J = np.array([(self.kin["a"].fk(q + d)[0][2] - self.kin["a"].fk(q - d)[0][2]) / 2e-5 for d in 1e-5 * np.eye(3)])
        moving = 0. if self.q is None else np.sign(q - self.q)
        load = (np.array([4., 2., .3]) * np.cos(q) * .25 - J * force) / 2.9 + .06 * moving
        load = np.rint((load + self.noise * self.rng.normal(size=3)) / self.step) * self.step
        self.q = q
        now = (q.copy(), load)
        self.late = (self.late or [now] * self.delay) + [now]
        q, load = self.late.pop(0)
        return api.Reading(t=t, age=.025 * self.delay, fresh=True, q={"a": q}, load={"a": load}, jaw={"a": .03},
                           jaw_load={"a": 0.}, wrist_N={"a": None})


class Fake:
    """The part of core.Controller that ``feel.touch`` uses."""

    def __init__(self, bench, q):
        self.kin, self.spec, self.step_s = bench.kin, bench.spec, bench.spec.period_s
        self.trim = {"a": np.zeros(4)}
        self.plain = SimpleNamespace(q={"a": q})

    def height(self, tag, q):
        return float(self.kin[tag].fk(q)[0][2])

    def wait(self, label):
        return self.kin["a"].nudge(self.plain.q["a"], self.trim["a"][:3])[0]


class Cell(unittest.TestCase):
    """A program that lands a dish by the load cell, and a cell without a value. rig/play.py can't go on then."""

    def test_the_run_ends_with_its_reason_before_anything_moves(self):
        case = sets.request("dev150", 18)
        prog = controllers.known(controllers.brief(case, {}), case["room"]).prog
        prog.c = dict(prog.c, mode="E")
        robot = attempts.Robot(prog.c, prog)
        first = robot.connect()
        for options in ({}, dict(centre=True), dict(gentle=True, guard=True)):
            for nothing in (None, float("nan")):
                ctl = control.make(prog, robot.spec, robot.kin, **options)
                with self.assertRaises(api.Stopped) as stop:
                    for n in range(100):
                        c = ctl.step(replace(first, t=.005 * n, wrist_N={"a": nothing, "b": -9.}))
                        self.assertEqual(c.phase, "Stand by")
                self.assertEqual(stop.exception.reason, "internal")
                self.assertIn("the load cell of hand a gives no value", str(stop.exception))
                self.assertLess(.005 * n, core.SILENT + .006)
            ctl = control.make(prog, robot.spec, robot.kin, **options)
            for n in range(200):                    # a gap shorter than that is bridged with the last value
                self.assertIsNotNone(ctl.step(replace(first, t=.005 * n, wrist_N={"a": None if n % 40 < 15 and n else -9., "b": -9.})))

    def test_a_program_that_does_not_need_the_cell_does_not_ask(self):
        _, prog = spoon()
        robot = attempts.Robot(prog.c, prog)
        ctl = control.make(prog, robot.spec, robot.kin)
        self.assertIs(type(ctl), play.HookPlayer)
        r = replace(robot.connect(), wrist_N={"a": None, "b": None})
        for n in range(100):
            self.assertIsNotNone(ctl.step(replace(r, t=.005 * n)))
        with self.assertRaises(api.Stopped) as stop:                # but a hand that feels by it does, with the net or without
            feel.Force("axial", robot.spec, robot.kin, "a")(r)
        self.assertIn("gives no value", str(stop.exception))


class Feel(unittest.TestCase):
    def test_joint_load_alone(self):
        s = feel.Settings(source="load", speed=.003, count=2, tare=(.25, .75), least=2.)
        worst = 0.
        for seed, low in enumerate((-5e-3, -2e-3, 0., 2e-3, 4e-3)):
            bench = Bench(table=low, seed=seed)
            q, _, _ = bench.kin["a"].ik((.36, 0., .029), None, np.array([1.2, -1.6, 0.]))   # tips on the believed table, z = 0
            ctl, log = Fake(bench, q), {}
            steps, found = feel.touch(ctl, "a", s, s.hover, -s.depth, log), None
            try:
                goal = next(steps)
                for i in range(1000):
                    ctl.reading = bench.read(goal, i * .025)
                    goal = next(steps)
            except StopIteration as stop:
                found = stop.value
            self.assertIsNotNone(found, log)
            worst = max(worst, abs(found - low))
            self.assertLess(bench.peak, 12.)
        self.assertLess(worst, 5e-4)

    def test_only_the_descent_is_called_feel_and_an_option_that_is_off_says_why(self):
        _, prog = spoon()
        robot = attempts.Robot(prog.c, prog)
        ctl = control.make(prog, robot.spec, robot.kin, feel=True, retry=True)
        ctl.k = round(next(s.t0 for s in ctl.prog.segments if s.name == "Grip") / .005) - 3
        r, heights, jaw = robot.connect(), [], set()
        while True:                                 # no physics: the readings stay, a touch comes after 0.6 s
            t = sum(p == "+feel" for p, _ in heights) * .005
            r = replace(r, t=r.t + .01, wrist_N={"a": 5. * (t > .6), "b": 0.})
            c = ctl.step(r)
            if c.phase == "Grip":
                break
            heights.append((c.phase, ctl.height("a", c.q["a"])))
            jaw.add(c.jaw["a"].force_N)                    # open until "Grip"
        z = np.array([h for p, h in heights if p == "+feel"])
        self.assertTrue((np.diff(z) < 0.).all())
        self.assertLessEqual(-np.diff(z).min() / .005, feel.Settings().speed + 1e-6)
        self.assertEqual({p for p, _ in heights}, {"Enter", "+feel", "+Back off"})
        self.assertEqual(jaw, {None})
        self.assertGreater(heights[-1][1] - z[-1], 4e-4)
        del prog.width
        log = control.make(prog, robot.spec, robot.kin, retry=True).log
        self.assertFalse(log["retry"]["on"])
        self.assertIn("prog.width", log["retry"]["why"])

    def test_a_second_attempt_keeps_the_height_that_the_first_one_felt(self):
        _, prog = spoon()
        robot = attempts.Robot(prog.c, prog)
        for options, felt in ((dict(feel=True, retry=True), [1]), (dict(retry=True), [2])):
            ctl = control.make(prog, robot.spec, robot.kin, **options)
            ctl.k = round(next(s.t0 for s in ctl.prog.segments if s.name == "Enter") / .005)
            r, phases, tries = robot.connect(), [], []
            while True:
                n = sum(p == "+feel" for p in phases[-200:])
                r = replace(r, t=r.t + .01, wrist_N={"a": 5. * (n * .005 > .6), "b": 0.}, jaw={"a": 0. if phases[-1:] == ["Grip"] else .09, "b": .09})
                c = ctl.step(r)
                if c is None:
                    break
                if c.phase == "+feel" and phases[-1:] != ["+feel"]:
                    tries.append(ctl.attempt)
                phases.append(c.phase)
            self.assertEqual((tries, ctl.attempt, ctl.log["retry"]["gave_up"]), (felt, 2, True), options)
            self.assertEqual([x["held"] for x in ctl.log["retry"]["checks"]], [False, False])

    def test_the_hand_beside_a_dish_never_jumps_and_keeps_what_the_camera_corrected(self):
        case = sets.request("dev150", 18)
        prog = controllers.known(controllers.brief(case, {}), case["room"]).prog
        robot = attempts.Robot(dict(prog.c, mode="E"), prog)
        ctl = control.make(prog, robot.spec, robot.kin, feel=dict(speed=.004))
        ctl.k = round(next(s.t0 for s in ctl.prog.segments if s.name == "Enter") / .005)
        ctl.reading = robot.connect()
        ctl.plain = play.HookPlayer.step(ctl, ctl.reading)
        for k in "ab":
            ctl.trim[k][:] = .004, -.003, .006, 0.
        part, = ctl.parts
        tag = part.probe["tag"]
        feeling, z = [], []
        for c in part.beside():
            z.append(ctl.height(tag, c.q[tag]))
            feeling.append(c.phase == "+feel")
        fall, feeling = -np.diff(z) / .005, np.array(feeling)
        self.assertLessEqual(fall[feeling[1:]].max(), .004 + 1e-6)      # the step into the first tick of feeling is in it
        for k in "ab":
            np.testing.assert_allclose(ctl.trim[k], (.004, -.003, 0., 0.), atol=1e-9)   # nothing was felt: planned height

    def test_needs_a_cell(self):
        bench = Bench(0.)
        with self.assertRaises(ValueError):
            feel.Force("axial", bench.spec, bench.kin, "a")


class Two(unittest.TestCase):
    """Two hands on a dish: where one of them feels, and how both give way while the jaws close."""

    def setUp(self):
        case = sets.request("homestwo", 8)
        self.prog = controllers.known(controllers.brief(case, {}), case["room"]).prog
        self.robot = attempts.Robot(dict(self.prog.c, mode="E"), self.prog)

    def test_the_place_beside_a_dish_keeps_what_was_asked_to_the_dish_alone(self):
        w = skills_bimanual.ExactWorld(self.prog.c, .020)
        base = self.prog.at(next(s.t0 for s in self.prog.segments if s.name == "Enter"))[2]
        for beside in (0., .015):
            part = feel.Feel(control.make(self.prog, self.robot.spec, self.robot.kin, centre=True), feel.Settings(beside=beside))
            q = np.stack([self.prog.at(next(s.t0 for s in self.prog.segments if s.name == "Enter"))[1][i] for i in (0, 1)])
            q["ab".index(part.probe["tag"])] = part.probe["above"]
            w.set(q[0], q[1], (base, 0., 0.), (self.prog.gap,) * 2)
            tag = part.probe["tag"]
            near = min((w.exact(g, o) if gap is None else gap for (g, o), gap in w.pairs().items()
                        if w.article[g] != w.article[o] and w.names[g if w.article[o] else o][:1] == tag), default=.020)
            self.assertEqual(part.probe["beside_mm"], 1e3 * beside)
            self.assertGreaterEqual(near, max(beside, .004))

    def test_hands_follow_the_push_of_one_finger_level_and_only_so_far(self):
        ctl = control.make(self.prog, self.robot.spec, self.robot.kin, centre=True)
        part, = ctl.parts
        self.assertTrue(part.on)
        r = self.robot.connect()
        names = {s.name: s for s in self.prog.segments}
        ctl.k = round(names["Enter"].t0 / ctl.step_s)
        at = {k: self.prog.at(names["Grip"].t0)[1][i] for i, k in enumerate("ab")}
        side = {k: ctl.kin[k].fk(at[k])[1][:, 1] for k in "ab"}
        push = {k: np.linalg.pinv(part.aim(k, at[k])) @ (n * side[k]) for k, n in (("a", 5.), ("b", -.3))}
        moved = []
        while True:
            r = replace(r, t=r.t + .005, q=at, load={k: push[k] if ctl.k > round(names["Grip"].t0 / ctl.step_s) else np.zeros(6) for k in "ab"})
            c = ctl.step(r)
            if c.phase not in ("Enter", "Grip"):
                break
            moved.append(ctl.trim["a"][:3].copy())
        level = side["a"] * (1., 1., 0.)            # the wall leans out: along the closing direction the hand moves 22 mm at 15 mm/s, a little more level
        self.assertLessEqual(np.linalg.norm(np.diff(moved, axis=0), axis=1).max(), .015 * .005 / np.linalg.norm(level) + 1e-9)
        np.testing.assert_allclose(moved[-1], .022 * level / (level @ level), atol=1e-6)
        self.assertEqual(ctl.trim["b"].tolist(), [0.] * 4)                                      # 0.3 N is noise
        self.assertAlmostEqual(ctl.log["centre"]["moved_mm"]["a"], 22., places=1)

    def test_the_camera_fills_in_the_height_only_where_nothing_is_felt(self):
        with patch.object(feel.Feel, "active", False):
            for fill in (False, True):
                ctl = control.make(self.prog, self.robot.spec, self.robot.kin, feel=True, look=dict(fill=fill))
                self.assertEqual(ctl.parts[0].s.height, fill)
        self.assertFalse(control.make(self.prog, self.robot.spec, self.robot.kin, feel=True, look=dict(fill=True)).parts[0].s.height)


class Planned(unittest.TestCase):
    """The switches of the planning step."""

    def test_roomy_asks_the_usual_question_last_and_the_robot_waits_for_the_search(self):
        from robot.home_layout import FULL
        for item in FULL:
            asked = list(roomy.questions(item))
            self.assertEqual(asked[-1], {})
            self.assertEqual(len(asked) > 1, item not in ("drawer", "cupboard"), item)
            self.assertEqual([q.get("level") for q in asked if q.get("open") and not q.get("extra")], [-.037, -.037, None, None, None] if item == "bin" else
                             [None] * 3 if item in ("bowl", "plate") else [])
        bins = sets.request("homesone", 46)
        for more, below in (({}, -.029), (dict(extra=.005), -.037), (dict(level=-.037), -.037)):       # a bin's level hold: higher when asked
            skill = skills.make(controllers.brief(bins, {}), bins["room"], **more)
            self.assertEqual({f[0]: f[2] for f in skill.families()}["level"], below)
        case = sets.request("homestwo", 22)
        given = controllers.brief(case, {}), controllers.anonymous(case["room"])
        usual, more = controllers.known(*given), controllers.known(*given, roomy=True)
        self.assertNotIn("think_s", usual.prog.notes)
        note = more.info["roomy"]
        self.assertEqual((note["usual"], note["extra_mm"]), (False, 5.))
        self.assertAlmostEqual(more.prog.notes["think_s"], core.SETUP + core.COMPILED * note["checks"], places=2)
        self.assertGreater(core.search_s(1000, "c: boxes only", "bowl"), core.search_s(1000, "python: any", "cup"))
        prog = short(more.prog)
        prog.notes["think_s"] = .05
        robot = attempts.Robot(prog.c, prog, {})
        ctl, r = control.make(prog, robot.spec, robot.kin), robot.connect()
        robot.enable()
        phases = []
        for _ in range(100):
            c = ctl.step(r)
            phases.append(c.phase)
            r = robot.step(c)
        self.assertEqual(phases[:11], ["+Think"] * 10 + ["Stand by"])
        self.assertEqual((robot.used["think"], ctl.log["think"]["extra_s"]), (robot.extra, .05))
        self.assertAlmostEqual(robot.extra, .05)
        self.assertNotIn("schedule", robot.mon.events)
        first = replace(play.Player(prog, robot.spec, robot.kin).step(r), phase="+Think")
        moves = dict(arm=dict(q=dict(first.q, b=first.q["b"] + .001)), base=dict(base=(first.base[0] + .001, 0.)), drives=dict(base=(first.base[0], .01)))
        for name, change in dict(stands={}, **moves).items():               # the only wait with every option off is no time to push anything
            robot = attempts.Robot(prog.c, prog, {})
            robot.connect(), robot.enable()
            robot.step(first)
            robot.step(replace(first, **change))
            self.assertEqual("schedule" in robot.mon.events, bool(change), name)

    def test_the_wider_search_starts_only_after_a_refusal_and_keeps_the_usual_gaps(self):
        case = sets.request("homesone", 50)
        given = controllers.brief(case, {}), controllers.anonymous(case["room"])
        with patch.object(wide, "plan", side_effect=AssertionError):
            self.assertNotIn("wide", controllers.known(*given, wide=True).info)
        with patch.multiple(wide, DRAWS=3000, REFINED=3000), patch.object(skills.PickPlace, "plan", lambda self: None):
            a, b = (controllers.known(*given, wide=True) for _ in range(2))
        self.assertIsNone(a.refusal)
        self.assertEqual(a.prog.recipe(), b.prog.recipe())          # a fixed count, not a fixed time
        self.assertGreaterEqual(a.prog.screen, skills.FLOOR)
        self.assertEqual(a.prog.notes["think_s"], a.info["wide"]["think_s"])
        self.assertGreater(a.info["wide"]["checks"], 6000)
        with patch.multiple(wide, DRAWS=3000, REFINED=3000, LESS=wide.LESS), patch.object(skills.PickPlace, "plan", lambda self: None):
            case = sets.request("homesone", 62)
            given = controllers.brief(case, {}), controllers.anonymous(case["room"])
            a, late, same = (controllers.known(*given, wide=w) for w in (True, dict(near=True, left=1.), {"near": False}))
            b, c = (controllers.known(*given, wide=dict(near=True)) for wide.LESS in (wide.LESS, 1.))      # with 1 m less of room allowed anything nearer will do
        far, near = (x.prog.notes["place_shift_mm"] for x in (a, c))
        self.assertGreater(far, 1e3 * wide.WORTH)                   # a nearer end place, if there is one, and never a farther one
        self.assertLess(near, far - 1e3 * wide.WORTH)
        self.assertEqual((c.info["wide"]["first_mm"], c.info["wide"]["nearer"]), (round(far, 1), True))
        self.assertGreater(c.prog.notes["think_s"], a.prog.notes["think_s"])
        self.assertGreaterEqual(c.prog.screen, skills.FLOOR)
        self.assertEqual(b.info["wide"]["nearer"], b.prog.recipe() != a.prog.recipe())
        self.assertGreaterEqual(b.prog.screen, a.prog.screen - .0005)                   # nearer never costs room
        self.assertEqual((late.prog.recipe(), late.info["wide"]["nearer"], same.prog.recipe()), (a.prog.recipe(), False, a.prog.recipe()))

    def test_the_second_camera_hands_over_one_more_frame_and_keeps_the_article_of_the_first(self):
        got = []

        def spy(case, *given, **options):
            got.append((given, options))
            return controllers.Plan(refusal="no_path")
        with patch.object(controllers, "camera", spy):
            for more in ({}, dict(cabinet=True, second=True)):
                r, = run.one(dict(set="homesone", index=2, controller="camera", conditions=["none"], planner=more))["runs"]
                self.assertEqual("image2" in r["hashes"], bool(more))
        one, two = got[0][0], got[1][0]
        self.assertEqual((len(one), len(two), two[2]), (2, 4, see.second()))
        np.testing.assert_array_equal(one[1], two[1])
        self.assertEqual((two[3].dtype, two[3].base, two[3].shape), (np.uint16, None, two[1].shape))
        brief = dict(controllers.brief(sets.request("homesone", 2), {}), camera_mount=controllers.MOUNT)
        for given, options in ((one, dict(second=True)), (two, {})):
            with self.assertRaises(ValueError):
                controllers.camera(brief, *given, **options)
        with patch.object(controllers, "_plan", lambda case, room, options, think_s=0.: controllers.Plan(believed=dict(room, think=think_s))):
            a, b = (controllers.camera(brief, *given, **options).believed for given, options in ((one, dict(cabinet=True)), (two, dict(cabinet=True, second=True))))
        self.assertEqual([a[k] for k in ("x", "y", "z", "yaw", "dims")], [b[k] for k in ("x", "y", "z", "yaw", "dims")])
        self.assertEqual((a["think"], b["think"]), (see.THINK, 2 * see.THINK))
        self.assertGreater(b["under"], a["under"] + .01)            # the first frame does not show this cabinet: the guess hangs lower than what the second sees

    def test_the_cabinet_comes_from_the_frame_or_hangs_as_low_as_the_frame_allows(self):
        for index, found in ((10, True), (2, False)):
            case = sets.request("homesone", index)
            brief, true = dict(controllers.brief(case, {}), camera_mount=controllers.MOUNT), case["room"]
            plan = []
            with patch.object(controllers, "_plan", lambda case, room, options, think_s=0.: controllers.Plan(believed=dict(room, think=think_s, left=options))):
                frame = controllers.picture(brief, true, 5)
                for more in ({}, dict(cabinet=True, rears=True, need=.008)):
                    plan.append(controllers.camera(brief, *frame, **more))
            old, new = (p.believed for p in plan)
            self.assertFalse(old.get("overhang"))
            self.assertEqual((old["think"], new["think"], new["left"], plan[1].info["seen"]["cabinet"]["found"]), (0., see.THINK, dict(need=.008), found))
            front, bottom = (d["wall"] + d["drive"] - d["overhang"] for d in (new, true)), (d["z"] + d["under"] for d in (new, true))
            (f, f_true), (b, b_true) = front, bottom
            self.assertLess(b, b_true + .002)
            self.assertLess(f, f_true + .003)
            if found:
                self.assertGreater(b, b_true - .005)
            parts = [w for w in new.get("observed_sides", ()) if w.get("partition")]
            self.assertTrue(parts)
            for w in parts:
                self.assertAlmostEqual(w["inner"], .5 * true["aisle"] - .019, delta=.006)


def opened(c, phase="+Back off"):
    return replace(c, phase=phase, jaw={k: api.Grip(g.open_m) for k, g in c.jaw.items()})


class Clock(unittest.TestCase):
    def test_same_robot_until_a_part_asks_for_time(self):
        _, prog = spoon()
        states = []
        for robot in (g7.G7Robot(prog.c, prog), attempts.Robot(prog.c, prog)):
            ctl = play.HookPlayer(prog, robot.spec, robot.kin)
            reading = robot.connect()
            robot.enable()
            for _ in range(300):
                reading = robot.step(ctl.step(reading))
            states.append(np.r_[robot.v.qpos, robot.v.qvel])
        np.testing.assert_array_equal(*states)

    def test_windows_wait_with_the_program(self):
        _, prog = spoon()
        robot = attempts.Robot(prog.c, prog, dict(feel=True))
        ctl = control.make(prog, robot.spec, robot.kin, feel=True)
        self.assertTrue(ctl.log["feel"]["on"])
        grip = robot.task.grip
        reading = robot.connect()
        robot.enable()
        c = ctl.step(reading)
        robot.step(c)
        for _ in range(20):
            robot.step(ctl.wait("feel"))
        self.assertAlmostEqual(robot.task.grip, grip + .1)
        self.assertAlmostEqual(robot.task.stop, prog.duration + .1)
        self.assertNotIn("schedule", robot.mon.events)
        robot.step(api.Command(t=0., q=c.q, jaw=c.jaw, base=c.base, phase="Lift"))
        self.assertIn("schedule", robot.mon.events)

    def test_second_attempt_gets_new_windows_and_keeps_the_first_place(self):
        _, prog = spoon()
        prog = short(prog)
        robot = attempts.Robot(prog.c, prog, dict(retry=True))
        ctl = play.Player(prog, robot.spec, robot.kin)
        reading = robot.connect()
        robot.enable()
        commands = [ctl.step(reading) for _ in range(ctl.ticks)]
        cut = round(prog.path.t[3] / .005)          # end of "Grip"
        origin = robot.task.origin.copy()
        for c in commands[:cut]:
            robot.step(c)
        first = robot.task
        for _ in range(50):
            robot.step(opened(commands[cut - 1]))
        for c in commands[round(prog.path.t[2] / .005):]:
            robot.step(c)
        self.assertIsNot(robot.task, first)
        self.assertEqual(robot.attempts, 2)
        np.testing.assert_array_equal(robot.task.origin, origin)
        self.assertAlmostEqual(robot.task.grip, prog.path.t[3] + .25)
        self.assertAlmostEqual(robot.task.stop, robot.i * robot.dt)
        self.assertNotIn("schedule", robot.mon.events)
        m = robot.score()["metrics"]
        self.assertEqual(m["attempts"], 2)
        self.assertAlmostEqual(m["extra"]["retry"], m["extra_s"])   # the failed grip, 0.4 s, and the way back, 0.25 s
        self.assertAlmostEqual(m["extra_s"], .65)

    def test_an_article_carried_while_the_windows_wait(self):
        """Lifted 25 mm in a "+" phase is out of the rules, 15 mm is not, and neither is 25 mm in the lift of the program."""
        _, prog = spoon()
        prog = short(prog)
        for phase, up, bad in (("+Back off", .025, True), ("+Back off", .015, False), ("Lift", .025, False)):
            robot = attempts.Robot(prog.c, prog, dict(retry=True))
            ctl = play.Player(prog, robot.spec, robot.kin)
            reading = robot.connect()
            robot.enable()
            for _ in range(round(prog.path.t[3] / .005)):
                c = ctl.step(reading)
                reading = robot.step(c)
            robot.v.joint("object").qpos[2] = robot.task.origin[2] + up
            robot.v.joint("object").qvel[:] = 0.
            robot.step(opened(c) if phase[0] == "+" else replace(c, phase=phase))
            self.assertEqual("schedule" in robot.mon.events, bad, (phase, up))

    def test_every_option_has_its_own_bounded_time(self):
        _, prog = spoon()
        clear = feel.clearance(prog, "a", "Grip")[0]
        self.assertLess(0., clear)
        grip, enter = (next(s for s in prog.segments if s.name == n) for n in ("Grip", "Enter"))
        z = attempts.allowance(prog, dict(feel=True, look=False))
        self.assertEqual(set(z), {"feel"})
        self.assertAlmostEqual(z["feel"], (.017 + clear) * (1000. + 50.) + .7)      # 1 mm/s down, 20 mm/s back
        self.assertGreater(attempts.allowance(prog, dict(feel=dict(speed=.0005)))["feel"], 1.9 * z["feel"])
        both = attempts.allowance(prog, dict(feel=True, retry=True, look=True))
        self.assertAlmostEqual(both["look"], 1.9)
        self.assertAlmostEqual(both["retry"], (grip.t1 - grip.t0) + 3 * (enter.t1 - enter.t0) + 1.08 + 1.9 + 2 * 3.9)
        alone = attempts.allowance(prog, dict(retry=True))["retry"]     # then the second attempt is the one that feels
        self.assertAlmostEqual(alone, both["retry"] - 1.9 + z["feel"])
        self.assertEqual(attempts.allowance(prog, {}), {})
        for options, phase, ticks, late in ((dict(look=True), "+Look", 380, 381), (dict(feel=True), "+Look", 0, 1), (dict(look=True), "+feel", 0, 1),
                                            (dict(look=True), "+Rest", 0, 1), ({}, "+feel", 0, 1)):
            robot = attempts.Robot(prog.c, prog, options)
            self.assertEqual(robot.limit, round((prog.duration + sum(robot.allowed.values())) / robot.dt))
            c = play.Player(prog, robot.spec, robot.kin).step(robot.connect())
            robot.enable()
            for n in range(1, late + 1):
                robot.step(replace(c, phase=phase))
                self.assertEqual("schedule" in robot.mon.events, n > ticks, (options, phase, n))
            self.assertAlmostEqual(robot.extra, sum(robot.used.values()))


class Rules(unittest.TestCase):
    """What a "+" phase may not hide (plant/attempts.py). Each case is a trick of check_plant/rogue.py in small."""

    @classmethod
    def setUpClass(cls):
        cls.prog = short(spoon()[1])
        cls.cut = round(cls.prog.path.t[3] / .005)  # end of "Grip"

    def play(self, options, ticks):
        robot = attempts.Robot(self.prog.c, self.prog, options)
        ctl = play.Player(self.prog, robot.spec, robot.kin)
        reading = robot.connect()
        robot.enable()
        commands = [ctl.step(reading) for _ in range(ctl.ticks)]
        for c in commands[:ticks]:
            robot.step(c)
        return robot, commands

    def late(self, robot):
        return "schedule" in robot.mon.events

    def test_nothing_waits_after_the_lift_has_begun_or_without_a_further_grip(self):
        robot, commands = self.play(dict(retry=True), self.cut + 1)
        self.assertFalse(self.late(robot))
        robot.step(opened(commands[self.cut]))      # one tick of the lift has passed
        self.assertTrue(self.late(robot))
        robot, commands = self.play(dict(retry=True), self.cut)
        robot.step(opened(commands[self.cut]))
        self.assertFalse(self.late(robot))
        robot.step(commands[self.cut])              # and on with the lift, as if nothing had been
        self.assertTrue(self.late(robot))

    def test_a_hand_that_closes_while_the_windows_wait_is_a_grasp_nobody_counts(self):
        for at, phase, jaw, bad in ((20, "+feel", api.Grip(.092), False), (20, "+feel", api.Grip(.092, 5.), True), (20, "+feel", api.Grip(.05), True),
                                    (self.cut, "+Back off", api.Grip(.092), False), (self.cut, "+Back off", api.Grip(.092, 5.), True), (20, "Stand by", api.Grip(.092, 5.), True)):
            robot, commands = self.play(dict(retry=True, feel=True), at)
            jaw = replace(jaw, open_m=self.prog.gap if jaw.open_m == .092 else jaw.open_m)
            robot.step(replace(commands[at], phase=phase, jaw={"a": jaw, "b": api.Grip(self.prog.gap)}))
            self.assertEqual(self.late(robot), bad, (at, phase, jaw))

    def test_with_every_option_off_nothing_waits_and_nothing_is_gripped_twice(self):
        """The trick of the third check: a whole empty grip at the very start moved the windows forward, and the time that it left was spent in "+" phases."""
        grip = round((self.prog.path.t[3] - self.prog.path.t[2]) / .005)
        for options in ({}, dict(feel=True), dict(centre=True), dict(retry=True)):
            robot, commands = self.play(options, 0)
            robot.step(replace(commands[0], phase="Grip"))
            self.assertTrue(self.late(robot), options)                      # at its first tick, whatever the options
            for c in [replace(commands[0], phase="Grip")] * (grip - 1) + [replace(commands[0], phase="+Enter")] * 20 + commands[:20]:
                robot.step(c)
                self.assertGreaterEqual(min([robot.extra, *robot.used.values()]), 0.)
            self.assertEqual(robot.attempts, 1)
        for options, bad in (({}, True), (dict(feel=True), True), (dict(retry=True), False)):
            robot, commands = self.play(options, self.cut)
            self.assertFalse(self.late(robot))
            robot.step(commands[self.cut - grip])                           # gripped once more, without a word in between
            self.assertEqual(self.late(robot), bad, options)
        for phase in ("+Enter", "+Rest", "+feel Enter", "+Think", "+Back off"):
            robot, commands = self.play({}, 5)
            robot.step(replace(commands[5], phase=phase))
            self.assertTrue(self.late(robot), phase)

    def test_who_feels_in_the_time_of_the_program_may_grip_when_it_was_planned(self):
        """The honest touch of score/rogue.py reaches faster and feels in the last second before the grip. Its windows go back, one attempt, nothing booked below zero."""
        grip, n = round(self.prog.path.t[2] / .005), 40
        for options, start, bad in ((dict(feel=True), grip, False), (dict(feel=True), grip + 15, False), (dict(feel=True), grip - 1, True), ({}, grip, True), (dict(look=True), grip, True)):
            robot, commands = self.play(options, 0)
            for i in range(start):
                robot.step(replace(commands[min(i, grip - 1)], phase="+feel Enter") if start - n <= i else commands[i])
            for c in commands[grip:]:
                robot.step(c)
            self.assertEqual(self.late(robot), bad, (options, start))
            self.assertGreaterEqual(min([robot.extra, *robot.used.values()]), 0.)
            if not bad:
                self.assertAlmostEqual(robot.extra, .005 * (start - grip))
                self.assertAlmostEqual(robot.used["feel"], robot.extra)
                self.assertAlmostEqual(robot.task.grip, .005 * start)
                self.assertAlmostEqual(robot.task.stop, self.prog.duration + robot.extra)
                self.assertEqual(robot.attempts, 1)
                robot.step(replace(commands[-1], phase="+feel Enter"))      # and what it gave back can't be spent any more
                self.assertTrue(self.late(robot))

    def test_a_push_and_a_press_between_two_grips_are_kept(self):
        self.prog.c["load_audit"] = True
        self.addCleanup(self.prog.c.pop, "load_audit")
        robot, commands = self.play(dict(retry=True), self.cut)
        robot.step(opened(commands[self.cut - 1]))
        joint, start = robot.v.joint("object"), robot.v.joint("object").qpos.copy()
        joint.qpos[1] += .012                       # pushed aside, and back again
        robot.step(opened(commands[self.cut - 1]))
        joint.qpos[:], joint.qvel[:] = start, 0.
        robot.step(opened(commands[self.cut - 1]))
        robot.task.audit.update(peak_N=33., over_ms=5.)
        for c in commands[round(self.prog.path.t[2] / .005):]:
            robot.step(c)
        self.assertEqual(robot.attempts, 2)
        self.assertGreater(robot.task.max_pre, .010)
        self.assertGreaterEqual(robot.task.audit["peak_N"], 33.)
        m = robot.score()
        self.assertIn("disturb", m["events"])
        self.assertNotIn("schedule", m["events"])

    def test_no_setting_and_no_planner_gets_more_than_the_limit(self):
        z = attempts.allowance(self.prog, dict(retry=dict(tries=100), look=dict(patience=60.), eye=dict(patience=60.), feel=dict(speed=1e-5)))
        self.assertEqual(z, {k: attempts.LIMIT[k] for k in ("feel", "look", "eye", "retry")})
        prog = copy.deepcopy(self.prog)
        prog.notes["think_s"] = 1000.
        self.assertEqual(attempts.allowance(prog, {}), dict(think=attempts.LIMIT["think"]))

    def test_a_brush_is_judged_in_every_phase_when_the_run_may_try_again(self):
        for options, peak in ((dict(retry=True), 41.), (dict(feel=True), 0.)):
            robot, _ = self.play(options, self.cut + 5)
            robot.tool["Place"] = 41.
            self.assertEqual(robot.score()["metrics"]["tool_N"], {"Place": 41.})
            self.assertEqual(robot.task.peak, peak)


class HandCamera(unittest.TestCase):
    """The depth camera on the hand: control/eye.py, plant/camera.py and the search in score/looks.py."""

    @classmethod
    def setUpClass(cls):
        bodies.settings("outboard155", "eyed")
        case = sets.request("homesone", 15)         # a mug
        cls.prog = controllers.known(controllers.brief(case, bodies.settings("outboard155", "eyed")), case["room"]).prog
        cls.prog.c = dict(cls.prog.c, mode="E")
        cls.grip = next(s for s in cls.prog.segments if s.name == "Grip")
        cls.enter = cls.prog.segments[cls.prog.segments.index(cls.grip) - 1]

    def robot(self, seed=0, **options):
        """A robot whose hand stands where it starts to go in, without driving there."""
        robot = plant.robot(self.prog, dict(eye=options or True), seed=seed)
        _, q, base, _, _ = self.prog.at(self.enter.t0)
        robot.v.qpos[robot.servo.q] = np.ravel(q)
        robot.v.qpos[0] += base
        mj.mj_forward(robot.m, robot.v)
        robot.camera.z = replace(robot.camera.z, blind=0.)
        return robot

    def shot(self, robot, seed=1):
        cam, rng = robot.camera, np.random.default_rng(seed)
        size = cam.o.height, cam.o.width
        return cam.shot(robot, 0., "a", (rng.normal(size=size), rng.random(size), rng.random((size[0] // 7, size[1] // 8)), rng.normal(size=4), .5))

    def test_the_hand_carries_its_weight_and_its_box(self):
        plain = hardware.build(dict(self.prog.c, variant=None), self.prog)[1]
        eyed = hardware.build(self.prog.c, self.prog)[1]
        self.assertAlmostEqual(float(eyed.body_mass.sum() - plain.body_mass.sum()), 2 * eye.WEIGHT, places=6)
        g = eyed.geom("aeye")
        self.assertEqual((int(g.contype[0]), int(g.group[0])), (1, eye.GROUP))
        o = eye.OPTICS
        np.testing.assert_allclose(o.axes @ o.axes.T, np.eye(3), atol=1e-12)
        self.assertAlmostEqual(np.degrees(2 * np.arctan(np.abs(o.rays[:, 0]).max())), o.across, delta=.6)
        self.assertAlmostEqual(np.degrees(2 * np.arctan(np.abs(o.rays[:, 1]).max())), 65., delta=1.)

    def test_rays_leave_out_nothing_that_is_near(self):
        rng, ways, gi = np.random.default_rng(3), eye.OPTICS.rays / np.linalg.norm(eye.OPTICS.rays, axis=1, keepdims=True), np.zeros(1, np.int32)
        for _ in range(12):                         # thin plates around the camera, as a bin or its own hand would be
            spec = mj.MjSpec()
            for _ in range(8):
                q = rng.normal(size=4)
                spec.worldbody.add_geom(type=mj.mjtGeom.mjGEOM_BOX, size=[.10, .05, .002], pos=rng.uniform(-.15, .15, 3), quat=q / np.linalg.norm(q))
            m = spec.compile()
            v = mj.MjData(m)
            mj.mj_forward(m, v)
            dist, geom = camera.cast(camera.unbound(m), v, np.zeros(3), ways, 1.)
            for i in range(0, len(ways), 97):
                d = mj.mj_ray(m, v, np.zeros(3), ways[i], camera.GROUPS, 1, -1, gi)
                self.assertEqual((gi[0], round(d, 9)), (geom[i], round(dist[i], 9)))

    def test_the_article_is_found_from_the_picture_and_what_is_believed(self):
        d = self.prog.c["room"]
        home = np.array([d["x"] + d["drive"], d["y"], d["z"], d["yaw"]])
        robot = self.robot()
        hand = robot.v.site("atcp")
        P, R = hand.xpos.copy(), hand.xmat.reshape(3, 3).copy()
        image = self.shot(robot).image
        for off in ((0., 0., 0.), (.007, -.006, .006), (-.007, .006, -.006)):      # the belief is wrong by this much
            found = eye.Finder(eye.shape(self.prog.c), home - (*off, 0.), True)(image, P, R, self.prog.gap)
            self.assertTrue(found.ok, found.why)
            self.assertLess(np.linalg.norm(found.error[:3] - off), .007, off)
        self.assertGreater(image[image > 0].min() * eye.OPTICS.unit, eye.OPTICS.near - 1e-3)
        empty = eye.Finder(eye.shape(self.prog.c), home, True)(np.zeros_like(image), P, R, self.prog.gap)
        self.assertFalse(empty.ok)

    def test_the_first_hand_of_an_exchange_drops_its_correction_before_the_other_comes(self):
        ctl = SimpleNamespace(prog=self.prog, arms="a", log={}, trim=dict(a=np.array([.004, -.011, .006, .01]), b=np.zeros(4)), step_s=.005, attempt=1, reading=None)
        part = eye.Eye(ctl)
        for name, still in (("Lift", True), ("Present", False)):
            for i in range(300):
                part.during(name, i / 300)
            self.assertEqual(bool(ctl.trim["a"].any()), still, name)
        self.assertFalse(ctl.trim["b"].any())

    def test_nothing_is_seen_through_the_hand_the_table_or_beside_the_picture(self):
        for name, change in (("behind the palm", lambda v, k, at, A: v.qpos.__setitem__(slice(k, k + 3), at - .30 * A[2])), ("under the table", lambda v, k, at, A: v.qpos.__setitem__(k + 2, v.qpos[k + 2] - .5)),
                             ("far away", lambda v, k, at, A: v.qpos.__setitem__(slice(k, k + 3), at + 1.5 * A[2]))):
            robot = self.robot(model="rays")
            v, hand = robot.v, robot.v.site("atcp")
            R = hand.xmat.reshape(3, 3)
            self.assertTrue(self.shot(robot).valid)
            change(v, int(robot.m.joint("object").qposadr[0]), hand.xpos.copy(), eye.OPTICS.axes @ R.T)
            mj.mj_forward(robot.m, v)
            self.assertFalse(self.shot(robot).valid, name)

    def test_a_part_of_the_error_stays_for_the_whole_run(self):
        robot = self.robot(model="rays")
        places = np.array([self.shot(robot, n).pose for n in range(40)])
        true = robot.v.body("article").xpos
        z = robot.camera.z
        self.assertGreater(np.linalg.norm(places.mean(axis=0)[:3] - true), .15 * .1 * z.side[0])
        self.assertGreater(places.std(axis=0)[:3].min(), 1e-4)
        other = np.mean([self.shot(self.robot(seed=7, model="rays"), n).pose for n in range(5)], axis=0)
        self.assertGreater(np.linalg.norm(other[:3] - places.mean(axis=0)[:3]), 1e-4)

    def test_every_frame_is_searched_before_the_controller_gets_it(self):
        hidden = dict(numbers=np.array([.123456789]), seeds=np.array([1e9]), text=set())
        nothing = SimpleNamespace(step=lambda reading: None, finish=lambda: None)
        plain = replace
        tricks = dict(none=lambda x, true: x, late=lambda x, true: plain(x, t=x.t + 1e-12), sigma=lambda x, true: plain(x, sigma=x.sigma * (1. + 1e-9)),
                      image=lambda x, true: plain(x, image=np.zeros(3)), exact=lambda x, true: plain(x, pose=np.r_[true[:3], x.pose[3]]), place=lambda x, true: plain(x, pose=np.r_[true[:3] + 1e-5, x.pose[3]]),
                      hidden=lambda x, true: plain(x, pose=np.r_[.123456789, x.pose[1:]]))
        pictures = dict(none=lambda x, true: x, pose=lambda x, true: plain(x, pose=true), number=lambda x, true: plain(x, image=_written(x.image)),
                        clean=lambda x, true: plain(x, image=np.where(x.image > 0, np.rint(np.nan_to_num(watch.see(robot.v.site("atcp"))[0]) / eye.OPTICS.unit), 0).astype(np.uint16)))
        for model, some in (("rays", tricks), ("pictures", pictures)):
            for name, change in some.items():
                robot = self.robot(model=model)
                robot.sent = api.Command(t=0., q={}, jaw={}, phase="+Look")
                robot.camera.z = replace(robot.camera.z, loss=0.)
                watch = looks.Watch(nothing, robot, hidden)
                shot = robot.camera.shot
                robot.camera.shot = lambda *a: change(shot(*a), watch.true_place("a"))

                def drive():
                    for i in range(60):             # nothing moves, only time goes on
                        base = api.Reading(t=i * .005, age=0., fresh=True, q={}, load={}, jaw={}, jaw_load={}, wrist_N={})
                        watch.step(replace(base, look=robot.camera.frame(robot, base)))
                    watch.finish()
                    self.assertGreater(watch.looks, 3)
                if name == "none":
                    drive()
                else:
                    with self.assertRaises(leaks.Leak, msg=(model, name)):
                        drive()


def _written(image):
    out = image.copy()
    out[0, :40] = 3000
    return out


class Scored(unittest.TestCase):
    """The whole way through score.run:one, with the short program in place of a planned one."""

    def job(self, **more):
        def known(case, room, **_):
            prog = short(controllers._plan(case, room, {}).prog)
            prog.width, prog.screen = .0134, 0.     # the hand closes on nothing: a miss
            return controllers.Plan(prog, believed=room)
        with patch.object(controllers, "known", known):
            return run.one({**dict(set="dev150", index=4, controller="known", conditions=["low+3", "none", "low-6"]), **more})

    def test_sprung_hand_height_errors_and_logs_of_their_own_run(self):
        """The hidden order of the runs, the decoy and the replay in a process that has no plant/ are all in it."""
        self.assertEqual(sets.request("dev150", 4)["task"], "spoon")
        with self.assertRaisesRegex(ValueError, "No scored run has the option retry, look"):
            self.job(hand="sprung", options=dict(look=True, retry=True))
        out = self.job(hand="sprung", options=dict(look=True, retry=True), study=True)
        self.assertEqual([r["request"].get("study") for r in out["runs"]], [True] * 3)
        self.assertEqual([r["condition"]["low_mm"] for r in out["runs"]], [3., 0., -6.])
        self.assertEqual(out["replay"]["runs"], 3)
        for r in out["runs"]:
            self.assertNotIn("broke", r["metrics"], r["metrics"].get("error"))
            self.assertEqual((r["hand"], r["stepper"], r["metrics"]["attempts"]), ("sprung", "c", 2))
            log = r["metrics"]["controller"]
            self.assertEqual([x["held"] for x in log["retry"]["checks"]], [False, False])
            self.assertNotIn("schedule", r["events"])
            self.assertAlmostEqual(r["metrics"]["extra_s"], sum(x.get("extra_s", 0.) for x in log.values()) + .4, places=2)    # and the failed grip
            self.assertTrue(log["look"]["on"])
        self.assertEqual({f"low{z:+d}" for z in range(-6, 7) if z}, {n for n in conditions.CONDITIONS if n.startswith(("low+", "low-"))})
        import plant
        self.assertFalse(hasattr(plant, "one"))     # there is no other entry for these runs


class Seen(unittest.TestCase):
    def test_a_mug_whose_stem_is_hidden_is_fitted_only_when_asked(self):
        from cxsense import optics, rim
        from fable import sight
        from robot.depth_pose import Unseen
        case, room = dict(task="mug"), dict(item="mug")
        with patch.object(optics, "Frame"), patch.object(rim, "body", side_effect=Unseen("stem_unknown")), patch.object(sight, "estimate", return_value=(room, None)) as fit, \
                patch.object(controllers, "_plan", side_effect=lambda case, room, options, *a: controllers.Plan(believed=room)):
            self.assertEqual(controllers.camera(case, None, None).refusal, "not_seen")
            fit.assert_not_called()
            self.assertEqual(controllers.camera(case, None, None, mug="either").believed, room)
            fit.side_effect = Unseen("nothing")
            self.assertEqual(controllers.camera(case, None, None, mug="either").refusal, "not_seen")


    def scene(self, high, screen=False, first=.75, seed=1):
        """A side return on the right from ``first`` to 1.15 m, a partition behind it, and the frame of the robot's camera. ``screen``: something hangs in front of its upper edge."""
        box = lambda a, b: f'<geom type="box" pos="{" ".join(f"{(x + y) / 2:.4f}" for x, y in zip(a, b))}" size="{" ".join(f"{(y - x) / 2:.4f}" for x, y in zip(a, b))}"/>'
        parts = [box((first, -.542, 0.), (1.15, -.5, high)), box((1.15, -.54, 0.), (1.5, -.502, 2.)), box((1.5, -1.5, 0.), (1.55, 1.5, 2.)), box((-1., -3., -.1), (3., 3., 0.))]
        if screen:
            parts.append(box((.20, -.36, .5), (.90, -.34, 1.5)))
        m = mj.MjModel.from_xml_string(f"<mujoco><worldbody>{''.join(parts)}</worldbody></mujoco>")
        v = mj.MjData(m)
        mj.mj_forward(m, v)
        cam = home_view.calibration(controllers.MOUNT)
        return cam, depth.Synthetic(cam, seed).read(m, v)

    def test_a_side_return_is_believed_lower_only_where_rays_pass_above_it(self):
        side = dict(sign=-1, inner=.5, near=.76, high=.7, start=.72, end=1.5, bounded=False, height=1.65, clear=.494, points=99)
        room = lambda **more: dict(observed_sides=[dict(side, **more)], skirt=-1)
        for high in (.75, .90, 1.05):
            for seed in range(3):
                frame = self.scene(high, seed=seed)
                front, rest = see.tops(room(), [frame])[0]["observed_sides"]
                self.assertGreater(front["height"], high + .013)            # 6 mm of these are for a first build whose hands sit too low
                self.assertLess(front["height"], high + .20)
                self.assertEqual((rest["height"], rest["end"], rest["start"]), (see.TALL, 1.5, front["end"]))
                self.assertLess(front["end"], 1.15 + see.STRIP)
                strips = see.tops(room(), [frame], flat=False)[0]["observed_sides"]
                self.assertEqual([strips[0]["start"], strips[-1]["end"]], [.72, 1.5])
                self.assertEqual([a["end"] for a in strips[:-1]], [b["start"] for b in strips[1:]])
                self.assertGreater(min(w["height"] for w in strips), high + .013)
                (_, low), = [(k, n["proved"]) for k, n in see.tops(room(), [frame])[1].items()]
                self.assertAlmostEqual(low + see.SPARE, front["height"])
                was = room(high=low - .005, height=low + .016, bounded=True)     # the estimate had seen this top: nothing changes
                self.assertEqual(see.tops(was, [frame])[0], dict(was, observed_sides=[dict(x, proved=True) for x in was["observed_sides"]]))

    def test_nothing_seen_above_a_side_return_never_makes_it_lower(self):
        side = dict(sign=-1, inner=.5, near=.76, high=.7, start=.72, end=1.5, clear=.494, points=99)
        cam, image = self.scene(.9)
        x, z = see.above([(cam, image)], side).T
        self.assertGreater(len(x), 500)
        away = image.copy()                                                 # the same picture without a single return from above the panel
        s = (.5 + cam.eye[1]) / np.maximum(-cam.rays[:, 1], 1e-6)
        height = cam.eye[2] + cam.rays[:, 2] * s
        away.ravel()[(cam.rays[:, 1] < 0.) & (height > .89)] = 0
        for frame in (self.scene(.9, screen=True), (cam, away), (cam, np.zeros_like(image))):
            for height, bounded in ((1.65, False), (.721, True)):           # the second was too low: it goes up
                old = dict(observed_sides=[dict(side, height=height, bounded=bounded)], skirt=-1)
                for flat in (True, False):
                    new, note = see.tops(old, [frame], flat)
                    self.assertEqual([w["height"] for w in new["observed_sides"]], [see.TALL])
                    self.assertIsNone(note["-1"]["proved"])

    def test_the_face_of_a_return_is_the_one_next_to_the_robot_with_tops_alone(self):
        """Request 82 of homesfive: 65 points on a slice through the front end of the right return, 59 on its inner face. The arm then passed over it and pressed on it with 77 N."""
        case = sets.request("homesfive", 82)
        brief, room = dict(controllers.brief(case, {}), camera_mount=controllers.MOUNT), case["room"]
        frame = controllers.picture(brief, room, conditions.hidden(sets.salt("homesfive"), case, "camera"))
        out = lambda d: {w["sign"]: 1e3 * (w["clear"] - .5 * room["aisle"] + .021) for w in d["observed_sides"] if not w.get("partition")}      # mm that it is believed too far out
        with patch.object(controllers, "_plan", lambda case, room, options, think_s=0.: controllers.Plan(believed=room)):
            plain, more, new, strip = (controllers.camera(brief, *frame, **k).believed for k in ({}, dict(cabinet=True, rears=True, board=True), dict(cabinet=True, rears=True, tops=True), dict(tops="strip")))
        for d in (plain, more):                                             # as it always was
            self.assertAlmostEqual(out(d)[-1], 29.5, delta=.1)
        for d in (new, strip):
            self.assertTrue(-9. < out(d)[-1] < 0., out(d))
            self.assertEqual(out(d)[1], out(plain)[1])
        faces = {w["inner"] for w in new["observed_sides"] if w["sign"] == -1}
        self.assertEqual((len(faces), len([w for w in new["observed_sides"] if w["sign"] == -1])), (1, 2))       # the partition behind it stands in the same plane

    def test_a_slice_of_the_back_wall_is_no_shelf_board(self):
        case = next(q for q in (sets.request("homesone", i) for i in range(75)) if q["task"] == "shelf" and q["cell"] == "same")
        brief = dict(controllers.brief(case, {}), camera_mount=controllers.MOUNT)
        with patch.object(controllers, "_plan", lambda case, room, options, think_s=0.: controllers.Plan(believed=room)):
            for high in (.25, .36):                                         # the second board hangs above the picture
                frame = controllers.picture(brief, dict(case["room"], headroom=high), 5)
                old, new = (controllers.camera(brief, *frame, cabinet=True, board=b).believed for b in (False, True))
                self.assertLess(new["headroom"], high + .003)
                if high == .25:
                    self.assertEqual(new, old)
                    self.assertGreater(new["headroom"], high - .003)
                else:
                    self.assertGreater(new["headroom"], old["headroom"] + .08)
                self.assertEqual(new, dict(old, headroom=new["headroom"]))

    def test_the_planner_gets_the_new_heights_only_when_asked(self):
        case = sets.request("homesone", 10)
        brief = dict(controllers.brief(case, {}), camera_mount=controllers.MOUNT)
        frame = controllers.picture(brief, case["room"], 5)
        with patch.object(controllers, "_plan", lambda case, room, options, think_s=0.: controllers.Plan(believed=dict(room, think=think_s, left=options))), \
                patch.object(see, "tops", side_effect=lambda d, frames, flat=True: (dict(d, tops=flat), {})) as tops:
            self.assertNotIn("tops", controllers.camera(brief, *frame, cabinet=True, rears=True).believed)
            tops.assert_not_called()
            for asked, flat in ((True, True), ("strip", False)):
                new = controllers.camera(brief, *frame, cabinet=True, rears=True, tops=asked).believed
                self.assertEqual((new["tops"], new["left"], new["think"]), (flat, {}, see.THINK))
                seen = controllers.camera(brief, *frame, cabinet=True, rears=True, tops=asked).info["seen"]
                self.assertEqual(seen.get("assumes"), [controllers.ASSUMES["tops"]] if flat else None)      # the record says what was taken for true
            self.assertNotIn("assumes", controllers.camera(brief, *frame, cabinet=True, rears=True, board=True).info["seen"])
            for more, want in ((dict(ample=True, edge=True), ["edge"]), (dict(ample=True, edge=True, tops=True), ["tops", "edge"]), (dict(ample=True, edge=dict(axes="x"), rears=True), ["edge"]), (dict(ample=True, edge=False), None)):
                self.assertEqual((controllers.camera(brief, *frame, **more).info.get("seen") or {}).get("assumes"), want and [controllers.ASSUMES[k] for k in want], more)
            self.assertNotIn("seen", controllers.known(case, case["room"], ample=True, edge=True).info)          # it is told where the worktop ends
            with self.assertRaises(ValueError):
                controllers.camera(brief, *frame, tops="low")


class Lists(unittest.TestCase):
    SECOND = "roomy", "feel15", "centre", "wide", "cabinet", "rears", "second", "steps", "steps-eye", "steps-eye-retry", "mug", "steps-camera"

    def test_every_comparison_runs_the_baseline_requests_with_its_own_options_alone(self):
        rigid, soft = dict(feel=True), dict(feel=dict(give=2.8))
        want = dict(feel=rigid, sprung=soft, look=dict(look=True), retry=dict(rigid, retry=True), all=dict(soft, look=True, retry=True))
        base = [dict(set="dev150", index=i, controller=c, conditions=list(conditions.MAIN)) for i in range(60) for c in ("known", "camera")]
        files = {p.stem: p for p in (Path(attempts.__file__).parent / "jobs").glob("*.jsonl")}
        self.assertEqual(set(files), {*want, *self.SECOND, "r4", "claim-r4", "claim-r6-once02", "claim-r6-once03", *(f"claim-r8-once0{k}" for k in (4, 5, 6, 7))})       # what the last six hold: tests/test_claimed6.py and test_claimed8.py
        self.assertAlmostEqual(2 * sprung.STIFFNESS * 1e-3, soft["feel"]["give"])       # N/mm, two fingers
        for name in want:
            jobs = [json.loads(x) for x in files[name].read_text().splitlines()]
            hand = {"hand": "sprung"} if name in ("sprung", "all") else {}
            self.assertEqual(jobs, [dict(b, options=want[name], **hand, **self.study(want[name])) for b in base], name)

    def test_the_lists_of_the_fourth_round_come_from_one_place_and_the_claim_holds_three_sides(self):
        dev, claim = ([json.loads(x) for x in (Path(attempts.__file__).parent / "jobs" / f"{n}.jsonl").read_text().splitlines()] for n in ("r4", "claim-r4"))
        self.assertEqual((dev, claim), (list(candidate.jobs("dev150")), list(candidate.jobs("once01", candidate.SIDES))))
        self.assertEqual((len(dev), len(claim), len({json.dumps(p, sort_keys=True) for p in claim})), (300, 900, 900))
        entry = json.loads((Path(sets.__file__).parent / "scenes/index.json").read_text())["once01"]
        self.assertEqual((entry["claim"], entry["say"]), ("once01-d51bd1ad039e", candidate.SAY))      # opened once, on 26 December 2026, for this list and this sentence
        for p in claim:                                                     # what score.sets.claim asks of a list
            self.assertTrue(p["set"] == "once01" and p["index"] in range(entry["cases"]) and isinstance(p["conditions"], list) and "claim" not in p)
        self.assertLessEqual({c for p in claim for c in p["conditions"]}, set(conditions.CONDITIONS))
        by = lambda name: [p for p in claim if {k: v for k, v in p.items() if k in ("options", "planner")} == candidate.SIDES[name][p["controller"]]]
        base = [dict(set="once01", index=i, controller=c, conditions=candidate.CONDITIONS, contacts="all") for i in range(150) for c in ("known", "camera")]
        self.assertEqual(by("base"), base)
        self.assertEqual(by("candidate"), [dict(p, set="once01") for p in dev])
        # p3d-steps: the list that it ran from, without its fifth condition and with the ticks kept, as steps04 had it
        steps = [json.loads(x) for x in (Path(attempts.__file__).parent / "jobs/steps.jsonl").read_text().splitlines()]
        same = lambda ps: sorted(json.dumps(dict(p, set="", conditions="", contacts=""), sort_keys=True) for p in ps)
        self.assertEqual(same(by("steps")), same(steps))
        for p in by("steps"):
            self.assertEqual(p, dict(p, set="once01", conditions=candidate.CONDITIONS, contacts="all"))
        self.assertFalse({"retry", "look", "eye"} & set(candidate.OPTIONS))

    def test_the_claim_is_one_sentence_and_fits(self):
        self.assertLessEqual(len(candidate.SAY), 900)
        self.assertNotRegex(candidate.SAY[:-1], r"\.\s|\n")
        order = [candidate.SAY.index(x) for x in ("(1) camera, candidate against the base controller without options", "(2) known, the same", "(3) camera, candidate against the options of p3d-steps",
                                                  "(4) known, candidate against the options of p3d-steps", "never as the claim.")]
        self.assertEqual((order, claimed.ORDER), (sorted(order), (("camera", "base"), ("known", "base"), ("camera", "steps"), ("known", "steps"))))
        for x in ("once01, 150 requests", "delivered with touch", f"condition {claimed.MAIN}", "two-sided sign test", f"level {100 * claimed.LEVEL:.0f} percent", "first comparison that is not significant ends the list"):
            self.assertIn(x, candidate.SAY)
        out = subprocess.run([sys.executable, "-m", "plant.candidate", "say"], cwd=Path(sets.__file__).parents[1], capture_output=True, text=True, check=True).stdout
        self.assertEqual(out, candidate.SAY + "\n")

    def study(self, options):
        """The options that are put aside run in studies alone, and their lists say so."""
        return {"study": True} if {"retry", "look", "eye"} & {*(options or {})} else {}

    def test_every_step_of_the_second_round_has_a_list_of_its_own_and_one_has_all(self):
        feel15, eyes, near = dict(feel=dict(beside=.015)), dict(cabinet=True, rears=True), dict(roomy=True, wide=True)
        both = lambda p: dict(known=p, camera=p)
        want = dict(roomy=(both(dict(roomy=True)), None), feel15=(both(None), feel15), centre=(both(None), dict(centre=True)), wide=(both(dict(wide=True)), None),
                    cabinet=(dict(camera=dict(cabinet=True)), None), mug=(dict(camera=dict(mug="either")), None), rears=(dict(camera=eyes), None), second=(dict(camera=dict(eyes, second=True)), None),
                    steps=(dict(known=near, camera=dict(near, **eyes)), dict(feel15, centre=True)))
        want["steps-camera"] = dict(camera=dict(want["steps"][0]["camera"], mug="either", tops=True, board=True)), want["steps"][1]
        want["steps-eye"] = want["steps"][0], dict(want["steps"][1], eye=True)
        want["steps-eye-retry"] = want["steps"][0], dict(want["steps"][1], eye=True, retry=True)
        loose = dict(want["steps"][1], eye=True, retry=dict(narrow=.004, share=.07))
        self.assertEqual(set(want), set(self.SECOND))
        for name, (planner, options) in want.items():
            jobs = [json.loads(x) for x in (Path(attempts.__file__).parent / "jobs" / f"{name}.jsonl").read_text().splitlines()]
            made = [dict(set="dev150", index=i, controller=c, conditions=[*conditions.MAIN, "firstbuild-high"], **(dict(planner=p) if p else {}),
                         **(dict(options=loose if (name, c) == ("steps-eye-retry", "camera") else options) if options else {}), **(dict(hand="eyed") if "eye" in name else {}), **self.study(options)) for i in range(150) for c, p in planner.items()]
            self.assertEqual(jobs, made, name)
        self.assertEqual(json.loads((Path(attempts.__file__).parent / "tuned.json").read_text())["untouched"], [])     # all 150 ran with the prototypes

    def test_the_requests_out_of_reach_are_as_the_search_left_them(self):
        z = json.loads((Path(attempts.__file__).parent / "unreachable.json").read_text())
        self.assertEqual([*z["requests"]], ["24", "54", "84", "114", "144"])
        for i, r in z["requests"].items():
            q = sets.request(z["set"], int(i))
            self.assertEqual((q["task"], q["cell"]), (r["task"], r["cell"]))
            self.assertAlmostEqual(r["free_above_mm"], 1e3 * (q["room"]["headroom"] - q["room"]["dims"][2]), delta=.06)
            self.assertLess(r["best_gap_mm"], 0.)


class Sprung(unittest.TestCase):
    def test_same_mass_and_named_geoms(self):
        sprung.install()
        _, prog = spoon()
        full, names = [], []
        for variant in (None, "sprung"):
            _, m, v, _, _ = hardware.build(dict(prog.c, **({"variant": variant} if variant else {})), prog)
            M = np.zeros((m.nv, m.nv))
            mj.mj_fullM(m, M, v.qM)
            dof = [m.joint(t + k).dofadr[0] for t in "ab" for k in ("lift", "shoulder", "elbow", "yaw", "pitch", "roll", "l", "r")]
            full.append(M[np.ix_(dof, dof)])
            names.append({m.geom(i).name for i in range(m.ngeom)})
        np.testing.assert_allclose(full[1], full[0], atol=1e-9)
        self.assertEqual(*names)
        give = m.joint("algive")
        self.assertAlmostEqual(give.stiffness[0] * sprung.TRAVEL, 4.2)      # N per finger at the inner stop
        np.testing.assert_allclose(give.range, (-sprung.TRAVEL, .0004))     # outward a little play


class Look(unittest.TestCase):
    def test_camera_reports_the_offset_late_and_the_wall_holds(self):
        _, prog = spoon()
        prog.c = dict(prog.c, mode="A")
        world = copy.deepcopy(prog.c["room"])
        world["y"] += .010
        lens = dict(noise=0., turn=0., mount=0., loss=0., far=9.)
        robot = control.robot(prog, dict(look=True), lens=lens, world=world)
        ctl = control.make(prog, robot.spec, robot.kin, look=True)
        self.assertFalse(any(x is robot or x is robot.v for x in vars(ctl).values()))
        reading, seen = robot.connect(), []
        robot.enable()
        for _ in range(40):
            if reading.look:
                seen.append(reading)
            reading = robot.step(ctl.step(reading))
        self.assertGreaterEqual(len(seen), 2)
        for r in seen:
            self.assertAlmostEqual(r.t - r.look.t, .050, places=6)
            error = r.look.pose[:3] - (world["x"] + world["drive"], prog.c["room"]["y"], world["z"])
            np.testing.assert_allclose(error, (0., .010, 0.), atol=.003)    # joint zeros are part of it


class Clear(unittest.TestCase):
    def test_list_is_public_and_separate(self):
        rows = scene.requests()
        self.assertEqual(len(rows), 45)
        self.assertEqual(len({r["seed"] for r in rows}), 45)
        self.assertTrue(all(12420000 <= r["seed"] < 12430000 and r["cell"] in ("room", "both") for r in rows))

    def program(self, room):
        _, prog = spoon()
        prog = short(prog)
        prog.c = dict(prog.c, room=room)
        prog.screen = 0.
        at, places = clear.spots(room, 1, clear.goal_pose(room)[0])
        prog.canister = dict(canister=1, start=at.tolist(), spot=places[0].tolist(), believed=[room["x"] + room["drive"], room["y"]])
        prog.clear = short(prog)
        return prog, at

    def test_its_own_table_from_the_common_scorer(self):
        prog, _ = self.program(controllers.anonymous(scene.request(0)["room"]))
        found = iter(((prog, dict(refused=None)), (None, dict(refused="canister"))))    # planned, then refused

        def plan(case, room, prepare):
            prepare(skills.make(case, room))
            return next(found)
        lines = []
        with patch.object(clear, "plan", plan):
            for i, names in ((0, ["low+6", "none"]), (3, ["none"])):
                p = dict(set=scene.SET, index=i, controller="known", conditions=names)
                lines.append(dict(status="done", params=p, record=json.loads(json.dumps(scene.one(p)))))
        lines.append(dict(status="timeout", params=dict(p, index=1), record=None, error="too slow"))
        first, = lines[0]["record"][scene.SET][:1]
        self.assertNotIn("broke", first["metrics"], first["metrics"].get("error"))
        self.assertEqual((first["request"]["set"], first["request"]["index"], first["request"]["task"]), ("canister45", 0, scene.requests()[0]["task"]))
        self.assertAlmostEqual(first["metrics"]["extra_s"], 2.8)
        self.assertEqual(first["metrics"]["fast"], "c")
        self.assertNotIn("schedule", first["events"])
        self.assertIn("canister", first["events"])          # nobody moved it: it does not stand in its new place
        with tempfile.TemporaryDirectory() as d:
            a, b = Path(d) / "a.jsonl", Path(d) / "b.jsonl"
            a.write_text("\n".join(map(json.dumps, lines)))
            b.write_text(json.dumps(dict(status="done", params=dict(p, set="dev150"), record=dict(runs=lines[0]["record"][scene.SET]))))
            with self.assertRaises(ValueError):
                table.load([str(a)])                        # the common table cannot take them
            with self.assertRaises(ValueError):
                scene.load([str(a), str(b)])                # and theirs takes nothing else
            runs, bad = scene.load([str(a)])
        self.assertEqual((len(runs), len(bad), {r["request"]["set"] for r in runs}), (4, 1, {"canister45"}))
        out = scene.text(runs, bad)
        self.assertIn("0 of 2 executed runs", out)
        self.assertIn("refused in 2 runs: canister 1, None 1", out)

    def test_first_program_runs_before_the_clock_and_a_tipped_canister_fails(self):
        p = scene.requests()[0]
        prog, at = self.program(sets.request(p["block"], p["index"])["room"])
        prog.c = dict(prog.c, mode="A")
        robot = control.robot(prog, dict(clear=True))
        ctl = control.make(prog, robot.spec, robot.kin, clear=True)
        fixed = {robot.m.geom(i).name for i in range(robot.m.ngeom)}
        self.assertEqual({"neighbor0", "neighbor1"} & fixed, {"neighbor0"})
        self.assertAlmostEqual(float(robot.m.body("canister").mass[0]), clear.MASS)
        reading = robot.connect()
        robot.enable()
        for _ in range(60):
            command = ctl.step(reading)
            self.assertTrue(command.phase.startswith("+Clear"))
            reading = robot.step(command)
        self.assertLess(robot.tilt(), .1)
        self.assertLess(np.linalg.norm(robot.can.xpos[:2] - at), .001)
        robot.v.joint("canister").qpos[3:] = (.7071, .7071, 0., 0.)
        mj.mj_kinematics(robot.m, robot.v)
        self.assertLessEqual({"canister", "place"}, set(robot.score()["events"]))


class Claim(unittest.TestCase):
    """plant/claimed.py on made-up batches: what it refuses, and where the list ends."""

    def batch(self, d, name, side, lost, name_of="dev150", change=None, **request):
        """One side as a finished batch. ``lost``: {controller: requests that fail at firstbuild}. ``change``: gets the rows before they are written."""
        plain = made(hits=[], hit_count=0, way=dict(way.NOTHING), press=dict(press.NOTHING))
        failed = made([("place", 16.)], hits=[], hit_count=0, way=dict(way.NOTHING), press=dict(press.NOTHING))
        rows = []
        for p in candidate.jobs(name_of, (side,)):
            runs = []
            for c in p["conditions"]:
                r = copy.deepcopy(failed if c == "firstbuild" and p["index"] in lost.get(p["controller"], ()) else plain)
                r.update(controller=p["controller"], options=table.options(p), condition=conditions.CONDITIONS[c].record())
                r["request"].update(set=name_of, index=p["index"], seed=p["index"], salt="s", task=("cup", "mug", "sink")[p["index"] % 3], cell=("same", "both")[p["index"] // 3 % 2], familiar=p["index"] // 3 % 2 == 0, **request)
                runs.append(r)
            rows.append(dict(status="done", commit="c" * 40, machine="m", params=p, record=dict(runs=runs)))
        if change:
            change(rows)
        path = Path(d) / name
        path.write_text("".join(json.dumps(x) + "\n" for x in rows))
        return str(path)

    def three(self, d, candidate=None, steps=None, base=None, **more):
        many = dict(known=range(30, 90), camera=range(30, 90))
        return [self.batch(d, n, n, z, **more) for n, z in (("candidate", candidate or dict(known=range(30, 34), camera=range(30, 38))), ("steps", steps or dict(known=range(30, 50), camera=range(30, 60))), ("base", base or many))]

    def test_four_comparisons_in_their_order(self):
        with tempfile.TemporaryDirectory() as d:
            text, data = claimed.report(self.three(d))
            lines = text.splitlines()
            at = [next(i for i, x in enumerate(lines) if x.startswith(f"({n}) {who}")) for n, who in ((1, "camera"), (2, "known"), (3, "camera"), (4, "known"))]
            self.assertEqual((data["stands"], at, data["simulated"], data["claim"]), ([1, 2, 3, 4], sorted(at), True, None))
            self.assertIn("90 -> 142 of 150, won 52, lost 0, p = 4.4e-16; +34.7 points, 95% by request", lines[at[0]])
            self.assertIn("130 -> 146 of 150, won 16, lost 0, p = 3.1e-05", lines[at[3]])
            self.assertTrue(lines[1].startswith("NO CLAIM. dev150 is a development set"), lines[1])
            self.assertLess(lines.index("PRIMARY, in the fixed order"), at[0])
            self.assertLess(at[3], next(i for i, x in enumerate(lines) if x.startswith("SECONDARY")))
            for k in ("tops", "edge"):
                self.assertEqual(lines.count("ASSUMED, camera, the candidate: " + controllers.ASSUMES[k]), 1)
            self.assertFalse([x for x in lines if x.startswith("ASSUMED, known")])
            with patch.object(sys, "argv", ["claimed", *(str(Path(d) / n) for n in ("base", "candidate", "steps")), "--out", str(Path(d) / "out/x.json")]), contextlib.redirect_stdout(io.StringIO()) as out:
                claimed.main()                                              # the order of the batches says nothing
            self.assertEqual(out.getvalue().splitlines()[2:], lines[2:])
            self.assertEqual([z["number"] for z in json.loads((Path(d) / "out/x.json").read_text())["comparisons"]], [1, 2, 3, 4])

    def test_the_first_that_is_not_significant_ends_the_list(self):
        some = dict(known=range(30, 90), camera=range(30, 90))
        with tempfile.TemporaryDirectory() as d:
            for name, more, stands, ends in (("the second", dict(candidate=dict(known=range(30, 85), camera=range(30, 38))), [1], "NOT SIGNIFICANT"),                  # 5 to 0, p = .06
                                             ("the first, the wrong way round", dict(candidate=dict(known=(), camera=range(0, 100)), steps=some), [], "the candidate delivers LESS"),
                                             ("the third", dict(steps=dict(known=range(30, 50), camera=range(30, 38))), [1, 2], "NOT SIGNIFICANT")):
                text, data = claimed.report(self.three(d, **more))
                first, second = text.split("SECONDARY")
                self.assertEqual((data["stands"], first.count("THE LIST ENDS HERE"), first.count("NOT CLAIMED, because the list ended above")), (stands, 1, 3 - len(stands)), name)
                self.assertIn(ends, first)
                self.assertEqual([f"\n({n}) " in second for n in (1, 2, 3, 4)], [n not in stands for n in (1, 2, 3, 4)], name)        # their numbers are not hidden, but stand below

    def test_what_is_not_complete_is_refused(self):
        def fail(rows):
            rows[7].update(status="error", error="died", record=None)
        def stopped(rows):
            rows[7].update(status="timeout", error="", record=None)
        def short(rows):
            rows[7]["record"]["runs"].pop()
        def double(rows):
            rows.append(copy.deepcopy(rows[7]))
        def other(rows):
            rows[7]["record"]["runs"][0]["options"] = dict(feel=True)
        def old(rows):
            for r in rows[7]["record"]["runs"]:
                del r["metrics"]["way"]
        def here(rows):
            rows[7]["record"]["runs"][0]["metrics"]["closed"] = controllers.HERE
        with tempfile.TemporaryDirectory() as d:
            whole = self.three(d)
            for change, why in ((fail, "1 jobs left no result, the first: error"), (stopped, "1 jobs left no result, the first: timeout"), (short, "Missing: 1 of 150 requests of steps, camera, firstbuild-high"),
                                (lambda rows: rows.pop(7), "Missing: 1 of 150 requests of steps, camera, none"), (double, "twice|double"), (other, "Not a side of the claim: 1 runs of camera feel=true"),
                                (old, "older ones"), (here, "beside what is hidden")):
                broken = self.batch(d, "broken", "steps", dict(known=(), camera=()), change=change)
                with self.assertRaisesRegex(ValueError, why):
                    claimed.report([whole[0], broken, whole[2]])
            with self.assertRaisesRegex(ValueError, "Missing: 150 of 150 requests of steps, known, none"):
                claimed.report([whole[0], whole[2]])
            with patch.object(claimed.table, "unfinished", lambda names: 3), self.assertRaisesRegex(ValueError, "3 jobs of .* are not finished"):
                claimed.report(whole)
            with patch.object(sys, "argv", ["claimed", whole[0]]), self.assertRaisesRegex(SystemExit, "REFUSED. Not complete"):
                claimed.main()

    def test_a_claimed_set_is_read_only_with_its_own_claim(self):
        entry = dict(kind="once", cases=150, sha256="x")
        opened = dict(entry, claim="once01-abc", commit="c" * 40, say=candidate.SAY)
        with tempfile.TemporaryDirectory() as d:
            with patch.object(sets, "listed", lambda: dict(once01=opened)):
                text, data = claimed.report(self.three(d, name_of="once01", claim="once01-abc"))
                self.assertEqual((data["claim"], text.splitlines()[1]), ("once01-abc", f"claim once01-abc: {candidate.SAY}"))
                self.assertNotIn("NO CLAIM", text)
                self.assertIn("What stands: (1), (2), (3), (4)\n", text)
            names = [str(Path(d) / n) for n in ("candidate", "steps", "base")]
            for z, why in ((entry, "names no claim on once01"), (dict(opened, claim="once01-other"), "3600 of 3600 runs don't carry claim once01-other"), (dict(opened, commit="d" * 40), "not from its commit"),
                           (dict(opened, say="known is better"), "opened for another claim: known is better")):
                with patch.object(sets, "listed", lambda: dict(once01=z)), self.assertRaisesRegex(ValueError, why):
                    claimed.report(names)


if __name__ == "__main__":
    unittest.main()
