"""The guard (control/guard.py): it stops a push, no healthy run, by seconds and not by readings, and says what it saw. Made-up readings; one second of physics."""
import dataclasses
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

import control
from control import guard
from plant import guard as study
from rig import api, play
from robot import home_room
from score import sets
from tests.test_control import short, spoon

ROLES = "lift", "shoulder", "elbow", "wrist_yaw", "wrist_pitch", "wrist_roll"
START = np.array([1., 0., 0., 0., 0., 0.])


class Down(api.Kinematics):
    """A hand that points straight down, turned up by the pitch."""

    def fk(self, q, base_x=0.):
        a, b = np.cos(q[4]), np.sin(q[4])
        return np.zeros(3), np.array([[b, 0., a], [0., 1., 0.], [-a, 0., b]])

    def ik(self, p, R, near, base_x=0.):
        return near, True, 1.


def spec(roles=ROLES, cell=True):
    joints = tuple(api.Joint(r, r, "m" if r == "lift" else "rad", -3., 3., 2., 10., r.startswith("wrist")) for r in roles)
    return api.RobotSpec("made up", "mock", dict(a=joints, b=joints), dict.fromkeys("ab", api.Jaw(.05, 20., .05)), .025, .2, wrist_force=cell, base="diff")


class Program:
    """Raises the lifts by 0.1 m/s from 0.5 s on, in one phase."""

    def __init__(self, phase="Reach", end=9.):
        self.phase, self.end, self.log = phase, end, dict(feel=dict(on=False))

    def goal(self, t):
        return START + np.array([.1 * max(0., t - .5), 0., 0., 0., 0., 0.])

    def step(self, r):
        if r.t >= self.end:
            return None
        return api.Command(t=r.t, q=dict(a=self.goal(r.t), b=START.copy()), jaw=dict.fromkeys("ab", api.Grip(.03, 7.)), base=(.4, .1), phase=self.phase)


def reading(t, a, b=START, cell=-10., load=0., turn=0., fresh=True, age=.02):
    return api.Reading(t=t, age=age, fresh=fresh, q=dict(a=np.array(a), b=np.array(b)), load=dict.fromkeys("ab", np.array([np.nan] * 3 + [load] * 3)), jaw=dict.fromkeys("ab", .03),
                       jaw_load=dict.fromkeys("ab", 0.), wrist_N=dict(a=cell, b=-10.), base=(.38, turn))


def drive(ctl, cycle, late=.05, until=3., **more):
    """Runs the robot at this cycle. Its joints are where the command of ``late`` seconds ago sent them. more: values of the reading as functions of time. -> (commands, the stop, times)"""
    out, n = [], 0
    while (t := n * cycle) < until:
        q = next((c.q["a"] for at, c in reversed(out) if at <= t - late + 1e-9), START)
        q = more["q"](t, q) if "q" in more else q
        try:
            c = ctl.step(reading(t, q, **{k: f(t) for k, f in more.items() if k != "q"}))
        except api.Stopped as stop:
            return out, stop, t
        if c is None:
            break
        out.append((t, c))
        n += 1
    return out, None, n * cycle


def guarded(phase="Reach", s=spec(), **settings):
    return guard.Guarded(Program(phase), s, dict.fromkeys("ab", Down()), guard.Settings(**settings))


class Rule(unittest.TestCase):
    CYCLES = .005, .027, .04, .056, .07

    def test_a_joint_that_follows_late_is_no_push(self):
        for cycle in self.CYCLES:
            for late in (.02, .05, .11):
                ctl = guarded()
                out, stop, _ = drive(ctl, cycle, late)
                self.assertIsNone(stop, (cycle, late))
                self.assertEqual([c.t for _, c in out], [t for t, _ in out])
                self.assertLess(ctl.log["guard"]["near"], 1.)

    def test_a_blocked_joint_stops_the_robot_after_the_same_time_at_every_cycle(self):
        stuck = lambda t, q: np.minimum(q, START + [.045, 9., 9., 9., 9., 9.])           # the lift comes 45 mm up and no further: 1 s
        for cycle in self.CYCLES:
            ctl = guarded()
            out, stop, t = drive(ctl, cycle, q=stuck)
            at = ctl.log["guard"]["t"]
            # its goal went past that at 0.95 s, 0.12 s may pass, 0.8 mm at 0.1 m/s, 0.04 s in a row: 1.118 s, and up to three cycles, because it needs a goal, a reading and one more
            self.assertTrue(1.11 <= at <= 1.12 + 3 * cycle, (cycle, at))
            self.assertEqual((stop.reason, stop.torque_cut), ("overload", None))
            self.assertRegex(stop.detail, r"^the lift of arm a stays \d+\.\d mm behind its goal in Reach, good runs at most 0\.4$")
            self.assertTrue(1. <= t - at <= 1. + cycle + 1e-9)

    def test_what_the_robot_does_after_it(self):
        stuck = lambda t, q: np.minimum(q, START + [.045, 9., 9., 9., 9., 9.])
        ctl = guarded()
        out, _, _ = drive(ctl, .005, q=stuck)
        at = ctl.log["guard"]["t"]
        after = [c for t, c in out if t >= at]
        self.assertEqual(len(after), 200)
        for c in after:
            self.assertEqual(c.base, (.38, 0.))                             # where it was measured, and no speed
            self.assertEqual(c.jaw["a"], api.Grip(.03, 7.))                 # keeps what it holds
            self.assertEqual(c.phase, "Reach")
            np.testing.assert_array_equal(c.q["b"], START)
        self.assertEqual([c.t for c in after], [t for t, _ in out if t >= at])       # the clock of the program goes on
        lift = np.array([c.q["a"][0] for c in after])
        self.assertAlmostEqual(lift[0], 1.045 - (.1 * (at - .12 - .5) - .045), delta=.0006)      # the drive wanted up and was held: back down by what it was behind, 5 mm
        self.assertEqual(len(set(lift[:50])), 1)
        self.assertEqual(lift[-1], lift[0])                                 # nothing pushes there any more
        self.assertEqual(ctl.log, dict(feel=dict(on=False), guard=dict(on=True, stopped=ctl.held[1], t=at, near=ctl.log["guard"]["near"])))

    def test_after_the_stop_a_joint_gives_way_to_what_still_pushes(self):
        def q(t, q):                                # held at 45 mm, pushed 5 mm further up at 1.5 s
            return START + [.050, 0., 0., 0., 0., 0.] if t > 1.5 else np.minimum(q, START + [.045, 9., 9., 9., 9., 9.])
        out, _, _ = drive(guarded(), .005, q=q)
        self.assertEqual(out[-1][1].q["a"][0], 1.05)

    def test_one_wrong_reading_and_lost_ones_stop_nothing(self):
        for cycle in self.CYCLES:
            far = {round(1. / cycle) + k for k in (0, 40)}
            q = lambda t, q: q + .5 * (round(t / cycle) in far)
            self.assertIsNone(drive(guarded(), cycle, q=q)[1])
        # repeated for 0.3 s with fresh=False: no word about the joints
        self.assertIsNone(drive(guarded(), .005, q=lambda t, q: START + .5 if 1. < t < 1.3 else q, fresh=lambda t: not 1. < t < 1.3)[1])

    def test_a_pull_may_load_what_a_free_arm_may_not(self):
        q = lambda t, q: q + [0., 0., 0., .05 * (t > 1.), 0., 0.]
        for phase, stops in (("Pull", False), ("Some new phase", False), ("Reach", True), ("Transfer", True), ("+Probe Enter", True), ("+Think", True)):
            stop = drive(guarded(phase), .025, q=q)[1]
            self.assertEqual(stop is not None, stops, phase)
        self.assertEqual([guard.kind(x) for x in ("+feel Enter", "+Back off", "+Enter", "Wipe")], ["hold", "hold", "touch", "touch"])

    def test_load_cell_and_turn(self):
        for more, said in ((dict(load=lambda t: .7 * (t > 1.)), "the wrist yaw of arm a reports a load of 0.70 in Reach"), (dict(cell=lambda t: -10. + 9. * (t > 1.)), "something pushes on hand a with [+]9 N"),
                           (dict(cell=lambda t: -10. - 9. * (t > 1.)), "something pushes on hand a with -9 N"), (dict(turn=lambda t: .01 * (t > 1.)), "the robot was turned by 10 mrad in Reach")):
            self.assertRegex(drive(guarded(), .025, **more)[1].detail, said)

        class Tilts(Program):
            def goal(self, t):
                return super().goal(t) + np.array([0., 0., 0., 0., min(max(0., t - .95), .8), 0.])

        ctl = guarded()
        ctl.ctl = Tilts()
        self.assertIsNone(drive(ctl, .005, cell=lambda t: -10. * np.cos(min(max(0., t - 1.), .8)))[1])       # its own weight, seen from a hand that tilts
        self.assertIsNone(drive(guarded(s=spec(cell=False)), .025)[1])                                               # a robot without the cell

    def test_a_robot_without_a_table_gets_no_guard_and_is_told(self):
        ctl = guarded(s=spec(("base_yaw", "shoulder", "elbow", "wrist_yaw", "wrist_pitch", "wrist_roll")))
        self.assertIsNone(drive(ctl, .025, q=lambda t, q: START)[1])
        self.assertEqual((ctl.log["guard"]["on"], ctl.log["guard"]["why"]), (False, "no limits are known for joints of the kind base_yaw"))

    def test_a_program_that_ends_or_breaks_after_the_stop_changes_nothing(self):
        class Breaks(Program):
            def step(self, r):
                if r.t > 1.4:
                    raise ZeroDivisionError
                return super().step(r)
        stuck = lambda t, q: START
        for inner in (Program(end=1.3), Breaks()):
            ctl = guarded()
            ctl.ctl = inner
            _, stop, t = drive(ctl, .005, q=stuck)
            self.assertEqual(stop.reason, "overload")
            self.assertLess(t, 1.5)
        ctl = guarded()                             # before a stop an error stays an error
        ctl.ctl = Breaks()
        with self.assertRaises(ZeroDivisionError):
            drive(ctl, .005)


class Option(unittest.TestCase):
    def test_off_by_default_and_silent_until_it_stops(self):
        _, prog = spoon()
        prog = short(prog)
        s, kin = spec(), dict.fromkeys("ab", Down())
        plain = control.make(prog, s, kin)
        self.assertIs(type(plain), play.HookPlayer)
        for options in ({}, dict(feel=True), dict(centre=True)):
            self.assertNotIsInstance(control.make(prog, s, kin, **options), guard.Guarded)
        ctl = control.make(prog, s, kin, guard=dict(spare=3.))
        self.assertIsInstance(ctl, guard.Guarded)
        self.assertIs(type(ctl.ctl), play.HookPlayer)
        self.assertEqual(ctl.guard.s.spare, 3.)
        q = prog.at(0.)[1]
        for n in range(100):
            r = reading(.005 * n, q[0], q[1])
            a, b = plain.step(r), ctl.step(r)
            self.assertEqual((a.t, a.phase, a.jaw, a.base), (b.t, b.phase, b.jaw, b.base))
            for tag in "ab":
                np.testing.assert_array_equal(a.q[tag], b.q[tag])

    def test_a_guard_that_only_watches_writes_down_the_stop_and_changes_nothing(self):
        held = lambda t: 1. + .1 * max(0., min(t, 1.) - .5)      # the lift stands still from 1 s on
        out = []
        for watch in (False, True):
            ctl = guard.Guarded(Program(end=2.), spec(), dict.fromkeys("ab", Down()), guard.Settings(watch=watch))
            sent, t, stop = [], 0., None
            try:
                while (c := ctl.step(reading(t, [held(t), *START[1:]]))) is not None:
                    sent.append((c.t, c.phase, c.q["a"].copy()))
                    t = round(t + .005, 6)
            except api.Stopped as e:
                stop = e
            out.append((ctl.log["guard"], sent, stop))
        (acts, _, stop), (watches, sent, none) = out
        self.assertIsNotNone(stop)
        self.assertIsNone(none)
        would, = watches["would"]                   # once for each phase
        self.assertEqual((would["t"], would["why"], would["kind"]), (acts["t"], acts["stopped"], "air"))
        self.assertNotIn("stopped", watches)
        self.assertEqual(len(sent), 400)
        self.assertTrue(all(np.array_equal(q, Program().goal(t)) for t, _, q in sent))

    def test_a_cell_without_a_value_is_not_judged(self):
        ctl = guard.Guarded(Program(end=1.), spec(), dict.fromkeys("ab", Down()))
        for n in range(200):
            t = .005 * n
            self.assertIsNotNone(ctl.step(reading(t, Program().goal(t - .05), cell=(None, float("nan"))[n % 2])))
        self.assertEqual(set(ctl.guard.weight), {"b"})

    def test_every_phase_has_a_kind(self):
        self.assertEqual([guard.kind(x) for x in ("+Edge", "+feel edge", "+Halt", "Land", "+feel Enter")], ["swing", "hold", "hold", "touch", "hold"])
        """What the table of the good runs was made from: the phases of all 15 tasks. A phase that is not named counts as one that touches, the widest limits."""
        self.assertEqual({k for k in guard.KIND.values()}, {"air", "hold", "swing"})
        order = [guard.MOST[k] for k in ("air", "hold", "touch")]
        for one, two in zip(order, order[1:]):
            for what in ("lag", "load"):
                self.assertTrue(all(one[what][r] <= two[what][r] for r in one[what]))
            self.assertTrue(one["cell"] <= two["cell"] and one["turn"] <= two["turn"])


class Study(unittest.TestCase):
    def test_rows_and_readings(self):
        r = dataclasses.replace(reading(1.5, START + .1, START - .1, load=.3, turn=.01), wrist_N=dict(a=-9.5, b=-10.))
        again = study.reading(study.row(r))
        for f in dataclasses.fields(r):
            a, b = getattr(r, f.name), getattr(again, f.name)
            if isinstance(a, dict):
                for tag in "ab":
                    np.testing.assert_array_equal(a[tag], b[tag])
            else:
                self.assertEqual(a, b, f.name)

    def test_a_step_stands_in_the_true_room_only_while_it_is_asked_for(self):
        q = sets.request("dev150", 63)
        plain = home_room.room(q["room"])
        with study.built([[-1, .5, .76, 1.34]]):
            other = sets.request("dev150", 63)
            self.assertIn('name="step0"', home_room.room(other["room"]))
        self.assertEqual(home_room.room(sets.request("dev150", 63)["room"]), plain)
        self.assertNotIn("step0", plain)


if __name__ == "__main__":
    unittest.main()
