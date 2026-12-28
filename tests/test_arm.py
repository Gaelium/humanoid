"""The arm behind the shared interface, on made-up time: limits, stops, the guard, the stop key, the fit and the gate.
Faults on the wall clock behind the real bridge code are arm/faults.py's job, through the queue."""
import argparse
import contextlib
import dataclasses
import datetime
import fcntl
import io
import json
import os
import re
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import mujoco
import numpy as np

from arm import calibrate, checklist, collect, faults, firm, fit, link, player, predict, replay, robot, room, run, setup, shake, simbus, stopkey, trial, sweep, watch
from arm import kin as K
from arm.bridge import drivers, server as bridge_server
from arm.mockbridge import carried
from rig import api, play, record

HERE = trial.HERE
CONFIG = setup.mock_config()
TEST = dict(object="block", pick="P4", goal="P6", turn=90)
AT = trial.place(TEST, trial.nominal_sheet())


def arm(condition=None, tell=None, **kw):
    q0 = player.home(trial.kinematics("stock"))
    scene, _ = trial.scene(TEST, condition or {}, 1, trial.nominal_sheet())
    a, bus = trial.direct(CONFIG, scene, q0, **kw)
    a.tell = tell or a.tell
    return a, bus, q0


def ready(condition=None, **kw):
    a, bus, q0 = arm(condition, **kw)
    a.connect()
    a.enable()
    return a, bus, q0


def command(a, q0, open_m=.04, force=None):
    return api.Command(t=a.reading.t, q={"a": np.array(q0)}, jaw={"a": api.Grip(open_m, force)})


class Owner_s_hands:
    """A terminal and somebody at it who does as the screen says: Enter when the arm is there, Enter when that starts the motion, a key at the end.
    keys: other answers to these sentences."""

    def __init__(self, a, **keys):
        self.a, self.said = a, []
        self.keys = {**{"THERE": b"\n", "Enter starts the motion now": b"\n", "The motion is over": b" "}, **{k.replace("_", " "): v for k, v in keys.items()}}
        a.tell, a.hold = self.tell, run.hold

    def press(self, key):
        os.write(self.master, key)

    def tell(self, s):
        self.said.append(s)
        for start, key in self.keys.items():
            if s.strip().startswith(start) and key:
                self.press(key)
                time.sleep(.12)                     # the clock of the arm is made up, that of the key's thread is not

    def __enter__(self):
        self.master, self.slave = os.openpty()
        self.tty = open(self.slave, closefd=False)
        self.patches = mock.patch("sys.stdin", self.tty), mock.patch.object(run, "guide", self.lifted)
        [p.start() for p in self.patches]
        return self

    unlifted = staticmethod(run.guide)

    def lifted(self, arm, q0, keys, tell=print):
        """The arm lay somewhere else, and they bring it by hand to where the test has put it, within a fifth of a second"""
        bus = getattr(arm.link.t, "bus", None)
        if bus is not None and bus.hand:
            carried(bus, 0., .1)
        return self.unlifted(arm, q0, keys, tell)

    def __exit__(self, *_):
        [p.stop() for p in self.patches]
        self.tty.close()
        os.close(self.master), os.close(self.slave)


class Loop(unittest.TestCase):
    def stops(self, a, reason, act, cut=True):
        with self.assertRaises(api.Stopped) as s:
            act()
        self.assertEqual((s.exception.reason, s.exception.torque_cut), (reason, cut), s.exception)
        self.assertEqual(a.state, "stopped")
        return s.exception

    def test_block_is_moved_through_the_one_loop(self):
        with tempfile.TemporaryDirectory() as tmp:
            r = trial.run(TEST, CONFIG, {}, 1, stream=Path(tmp) / "run.jsonl")
            rows = record.read_stream(Path(tmp) / "run.jsonl")
        self.assertTrue(r["delivered"], r["metrics"])
        self.assertEqual({x["kind"] for x in rows}, {"header", "mark", "cmd", "read", "end"})
        self.assertTrue(all(len(x["raw"]) == 7 for x in rows if x["kind"] in ("cmd", "read")))
        self.assertNotIn("errors", json.dumps(rows[0]))
        from arm.replay import replay
        self.assertLess(max(replay(rows)["rms_mrad"]), 3.)

    def test_command_outside_limits_is_never_sent(self):
        for joint, value in ((3, 2.), (0, np.nan), (5, np.inf)):
            a, bus, q0 = ready()
            n, bad = a.writes, np.array(q0)
            bad[joint] = value
            self.stops(a, "joint_limit", lambda: a.step(command(a, bad)))
            self.assertEqual(a.writes, n)
            self.assertFalse(bus.on)
        a, bus, q0 = ready()
        self.stops(a, "joint_limit", lambda: a.step(command(a, q0, open_m=.2)))

    def test_every_servo_is_checked_every_cycle(self):
        for kind, reason in (("thermal", "overtemp"), ("overload", "overload")):
            for servo in range(1, 8):
                a, bus, q0 = ready()
                bus.inject_fault(kind, [servo])
                a.step(command(a, q0))                      # one bad reading may be a bad byte
                self.assertIn(f"servo {servo}", str(self.stops(a, reason, lambda: a.step(command(a, q0)))))

    def test_heat_is_seen_while_another_servo_is_silent(self):
        a, bus, q0 = ready()
        bus.mute = {3}
        bus.inject_fault("thermal", [6])
        a.step(command(a, q0))
        self.stops(a, "overtemp", lambda: a.step(command(a, q0)), cut=None)     # and nobody knows whether servo 3 let go

    def test_one_bad_reading_does_not_stop(self):
        a, bus, q0 = ready()
        for fault in ("overload", "thermal", "overload"):
            bus.inject_fault(fault, [2])
            a.step(command(a, q0))
            bus.clear_faults()
            for _ in range(4):
                a.step(command(a, q0))
        self.assertEqual(a.state, "enabled")

    def test_a_fault_in_every_second_or_third_reading_adds_up(self):
        """Round 2 forgave every bad reading at the next good one, so such a fault never stopped the arm."""
        for name, reason, spoil in (("overload", "overload", lambda b: b.inject_fault("overload", [2])), ("heat", "overtemp", lambda b: b.inject_fault("thermal", [3])),
                                    ("cold", "bad_reading", lambda b: setattr(b, "cold", {3})), ("volts", "low_voltage", lambda b: setattr(b, "volts", 7.)),
                                    ("silent", "lost_messages", lambda b: setattr(b, "mute", {2})), ("restart", "servo_restart", lambda b: b.restart(5))):
            for every, most in ((1, 4), (2, 12), (3, 32)):
                with self.subTest(name, every=every):
                    a, bus, q0 = ready()
                    a.step(command(a, q0))
                    bus.every, n = every, []
                    spoil(bus)
                    with self.assertRaises(api.Stopped) as s:
                        for _ in range(60):
                            n.append(1)
                            a.step(command(a, q0))
                    self.assertEqual(s.exception.reason, reason)
                    self.assertLessEqual(len(n), most)

    def test_silent_servo_and_failed_bus(self):
        a, bus, q0 = ready()
        bus.mute = {3}
        self.assertFalse(a.step(command(a, q0)).fresh)
        a.step(command(a, q0)), a.step(command(a, q0))
        self.stops(a, "lost_messages", lambda: a.step(command(a, q0)), cut=None)       # a servo that says nothing does not confirm its torque-off either
        self.assertFalse(bus.on)
        a, bus, q0 = ready()
        bus.inject_fault("buserror")
        self.stops(a, "bus_error", lambda: a.step(command(a, q0)), cut=False)
        self.assertTrue(bus.on)                             # and the arm says so instead of claiming a cut
        self.assertFalse(a.keep_cutting(.3))
        bus.clear_faults()
        self.assertTrue(a.keep_cutting(.3))
        self.assertFalse(bus.on)

    def test_an_encoder_that_freezes_while_the_arm_holds_still(self):
        """Its servo then runs away and nothing shows: the reading is right where it should be. So every resting goal trembles, and the reading must too."""
        for servo in range(1, 7):
            a, bus, q0 = ready()
            for _ in range(60):
                a.step(command(a, q0))
            self.assertTrue((a.followed >= .2).all(), a.followed)
            t = a.clock()
            bus.stick([servo])

            def go():
                for _ in range(60):
                    a.step(command(a, q0))
            self.assertIn(f"servo {servo}", str(self.stops(a, "overload", go)))
            self.assertLess(a.stopped_at - t, .8)

    def test_an_arm_held_fast_before_it_trembled_is_not_stopped(self):
        """A joint that has never followed is not watched this way, not even at the widest trembling: Held.follows and the owner decide about that one."""
        a, bus, q0 = ready()
        a.step(command(a, q0))
        a.gate, a.way, a.widest = np.ones(6), np.full(6, .03), np.full(6, .03)
        for _ in range(100):
            a._moves(.04)
        self.assertEqual(a.state, "enabled")
        a.followed = np.array([0., 0., .2, 0., 0., 0.])     # and one that followed in this rest is
        self.assertIn("servo 3", str(self.stops(a, "overload", lambda: a._moves(.04))))

    def test_a_servo_says_how_hard_it_holds(self):
        """The P value in a servo's memory decides what a lag means. The factory writes 32, the software of the arm's kit 16. It is read, never written, and without it there is no torque."""
        for P in (32., 16.):
            a, bus, q0 = ready(dict(gain=P, big_Nm=14., gear_load=.1, gear_mrad=4., dead_ticks=2.))
            np.testing.assert_allclose(a.stiff, link.DUTY * P)
            np.testing.assert_allclose(a.dead, 2. / 651.9)
            np.testing.assert_allclose(a.soft, 32. / P)
            self.assertEqual(a.loop[4][0], P)
            a.stop("owner_key")
        for said in ({}, {i: (0, 32, 0, 1, 1) for i in range(1, 8)}, {i: (32, 32, 0, 1, 1) for i in range(1, 7)}):
            a, bus, q0 = arm()
            bus.read_loop = lambda ids: {i: said.get(i) for i in ids}
            with self.assertRaisesRegex(api.Stopped, "do not say how hard they hold their places"):
                a.connect()
            self.assertFalse(bus.on)
        self.assertNotRegex("".join((HERE / f"{n}.py").read_text() for n in ("robot", "link", "run", "calibrate")), "write_gains|update_gains|set_gains")

    STIFF = dict(gain=16., friction_scale=1.6, big_Nm=14., gear_load=.15, gear_mrad=8., dead_ticks=1., load_noise=.01)

    def test_a_trembling_that_moves_nothing_grows(self):
        """A healthy arm with the P value of its kit's software and 1.6 times the friction of the bench: with the trembling of before no joint proved itself in 5 s. It grows in steps, only where a joint does not follow,
        never beyond what arm/results/shake.json was counted with, and at any cycle."""
        for ms in (27., 40., 62.):
            with self.subTest(ms=ms):
                a, bus, q0 = ready(dict(self.STIFF, read_ms=ms - 4.), limits=robot.Limits(period_s=min(.040, 1e-3 * ms), cycle_s=(0., 1.)))
                self.assertTrue((np.abs(a.way) <= .022 + 1e-9).all())
                t, wide = a.clock(), []
                while a.clock() - t < run.LET_GO_S and not (a.proved >= a.limits.proven[1]).all():
                    a.step(command(a, q0))
                    wide.append(np.abs(a.shook).max())
                self.assertTrue((a.proved >= a.limits.proven[1]).all(), a.proved)
                self.assertLess(a.clock() - t, run.WARN_S)
                self.assertTrue(.022 < max(wide) <= a.widest.max() + 1e-9 <= a.limits.widest + 1e-9, (max(wide), a.widest))
        self.assertLess(np.degrees(a.limits.widest), 3.)                    # as the page says
        limits = robot.Limits(grows=(1., 0., 0.))
        a, bus, q0 = ready(self.STIFF, limits=limits)
        with contextlib.suppress(api.Stopped):
            for _ in range(125):
                a.step(command(a, q0))
        self.assertFalse((a.proved >= limits.proven[1]).any(), a.proved)

    def test_it_grows_only_where_a_joint_stands_still(self):
        a, bus, q0 = ready(dict(gain=16., friction_scale=.6, big_Nm=18., gear_load=.02, gear_mrad=1., dead_ticks=1.), limits=robot.Limits(lone=np.inf))       # P 16, little friction and hardly any play; and time to see it
        bus.stick([5])
        for _ in range(100):
            a.step(command(a, q0))
        self.assertAlmostEqual(abs(a.way[4]), a.widest[4])
        self.assertGreater(a.widest[4], .035)
        self.assertLess(np.abs(np.delete(a.way, 4)).max(), .7 * a.widest[4])
        self.assertEqual(a.proved[4], 0.)
        self.assertTrue((np.delete(a.proved, 4) > 1.).all())

    def test_what_does_not_count_as_following(self):
        """An encoder that stands still, one whose last digit flickers by 2 ticks to either side, and one that creeps away by itself, whatever the cycle"""
        for ms in (27., 40., 62.):
            for name, shows in (("frozen", lambda n, t: 0), ("flickers", lambda n, t: (n * 7919 % 5) - 2), ("creeps", lambda n, t: 40. * t), ("creeps back", lambda n, t: -25. * t), ("creeps and flickers", lambda n, t: 20. * t + (n * 7919 % 5) - 2)):
                with self.subTest(name, ms=ms):
                    a, bus, q0 = ready(dict(read_ms=ms - 4.), limits=robot.Limits(period_s=min(.040, 1e-3 * ms), cycle_s=(0., 1.)))
                    r, n = a.reading, []
                    place = r.q["a"].copy()
                    a.gate, a.way, a.widest, a.put = np.ones(6), np.full(6, .03), np.full(6, .03), place
                    for i in range(int(7000 / ms)):
                        a.reading = dataclasses.replace(r, q={"a": place + np.round(shows(i, 1e-3 * ms * i)) / 651.9})
                        a._moves(1e-3 * ms)
                    self.assertLess(a.proved.max(), a.limits.proven[1])
                    self.assertEqual(a.state, "enabled")

    def test_a_reading_has_to_go_with_its_goal(self):
        """An encoder that froze while its last digits jump by 3 or 4 ticks passed for one that lives. Now it has to go as its goal goes: stopped within seconds at every cycle, and no joint of a healthy arm is taken for one"""
        for ms in (36., 48., 62.):
            for servo, kind in ((None, ""), (1, "flickers by 3"), (3, "flickers by 4"), (6, "flickers by 3"), (6, "flickers by 4")):
                with self.subTest(ms=ms, servo=servo, kind=kind):
                    a, bus, q0 = ready(dict(read_ms=ms - 4.), limits=robot.Limits(period_s=min(.040, 1e-3 * ms), cycle_s=(0., 1.)))
                    if servo:
                        shake.sick(kind, servo - 1)(bus, np.random.default_rng(servo))
                    t, unlike = a.clock(), np.zeros(6)
                    with contextlib.suppress(api.Stopped):
                        while a.clock() - t < 9.:
                            a.step(command(a, q0))
                            unlike += 1e-3 * ms * a.unlike
                    if servo:
                        self.assertIn(a.rule, ("frozen", "load"), a.why)           # at 62 ms the wrist roll of this arm swings so hard after its lost encoder that its load is seen first
                        self.assertTrue(a.rule == "load" or unlike[servo - 1] > 0.)
                        self.assertEqual(np.delete(unlike, servo - 1).max(), 0.)
                        self.assertRegex(a.why[1], f"servo {servo} ")
                        self.assertLess(a.clock() - t, 4.)
                    else:
                        self.assertEqual(a.state, "enabled")
                        self.assertLess(unlike.max(), .5)

    def test_which_readings_go_with_their_goal(self):
        """The measure by itself, on made-up readings over 6 s and at three cycles: late answers, small ones and slow ones are fine, jumping digits and a number that creeps are not. A goal at rest says nothing"""
        swings = lambda t: .022 * 2. / np.pi * np.arcsin(np.sin(2. * np.pi * t / .8))
        for ms in (36., 48., 62.):
            t = np.arange(0., 6., 1e-3 * ms)
            jumps = np.random.default_rng(3).integers(-4, 5, len(t)) / 651.9
            for name, goal, reads, unlike in (("follows, 0.15 s late", swings(t), swings(t - .15), False), ("a fifth of the way", swings(t), .2 * swings(t - .1), False), ("travels", .2 * t, .2 * (t - .1), False), ("travels a fifth as far", .2 * t, .04 * t, True),
                                              ("digits jump", swings(t), jumps, True), ("digits jump on the way", .2 * t, jumps, True), ("creeps", swings(t), .04 * t, True), ("rests", 0. * t, jumps, False)):
                with self.subTest(name, ms=ms):
                    a, _, _ = ready()
                    now = [0.]
                    a.clock, a.trail = lambda: now[0], []
                    for x, g, q in zip(t, goal, np.round(reads * 651.9) / 651.9):
                        now[0], a.put = x, np.full(6, g)
                        a._alike(np.full(6, q))
                    self.assertEqual(a.unlike.tolist(), [unlike] * 6)

    def test_a_joint_alone_has_a_second(self):
        """An encoder that froze 0.5 to 2 s after the torque had until the 6 seconds were over, and its servo drove the arm off meanwhile. Now it has 1 s from the widest trembling on, once the other five have followed. Not if a
        second joint stands still too: that is a hand, or an arm that is stiff"""
        before, now = ([x for x in shake.pair(dict(do="sick", kinds=["early"]), 111901, 16., old)] for old in (True, False))
        self.assertTrue(all(x["came"] and x["rule"] not in (None, "key") and not x["began"] for x in now))
        self.assertLess(max(x["after_s"] for x in now), 4.)
        self.assertLess(np.median([x["after_s"] for x in now]), .7 * np.median([x["after_s"] for x in before]))
        self.assertLess(max(x["off_mm"] for x in now), .5 * max(x["off_mm"] for x in before))
        for servos, soon in (([5], True), ([5, 6], False)):
            with self.subTest(servos=servos):
                a, bus, q0 = ready()
                bus.stick(servos)
                t = a.clock()
                with contextlib.suppress(api.Stopped):
                    while a.clock() - t < run.LET_GO_S:
                        a.step(command(a, q0))
                self.assertEqual(a.clock() - t < 3.5, soon, a.why)

    def test_the_wrist_roll_has_a_bound_of_its_own(self):
        """The built arm gives it no stop, and the jaw's cable turns with it. No try is lost by the bound: those of the spoon that the planner once turned round go the other way round now"""
        spec = robot.spec_for(CONFIG)
        roll = spec.arms["a"][5]
        self.assertEqual((roll.lower, roll.upper), (-robot.Limits.roll, robot.Limits.roll))
        self.assertLess(np.degrees(robot.Limits.roll), 121.)
        wide = robot.spec_for(CONFIG, robot.Limits(roll=np.pi))
        self.assertGreater(wide.arms["a"][5].upper, 3.)
        most = lambda t, spec: max(np.abs(np.asarray(s.path)[:, 5]).max() for s in player.plan(trial.place(t, trial.nominal_sheet()), spec, trial.kin_for(spec), **predict.OPTIONS.get("spoon", {})))
        for pick, goal in (("P1", "P4"), ("P7", "P1"), ("P8", "P1")):          # three of the nine; it refuses none of the tries that it accepted before (counted by hand: block 144, spoon 72, plate 6)
            t = dict(object="spoon", pick=pick, goal=goal, turn=90)
            self.assertGreater(most(t, wide), 2.9)
            self.assertLess(most(t, spec), .7)
        a, bus, q0 = ready()
        with self.assertRaises(api.Stopped):                        # and nobody else's goal gets past it
            for x in np.linspace(q0[5], 2.4, 400):
                a.step(command(a, np.r_[q0[:5], x]))
        self.assertLess(abs(a.goal[5]), robot.Limits.roll + .1)
        self.assertEqual(a.why[0], "joint_limit", a.why)

    def test_the_trembling_was_counted(self):
        """arm/results/shake.json: on made-up arms with servos as others have measured them the trembling of before stopped most healthy arms at the P value of the kit's software. Now none is stopped, no encoder that stands
        still, flickers or creeps gets to the motion, and the forearm, where the owner's hand is, goes to and fro by less than 20 mm."""
        z = json.loads((HERE / "results" / "shake.json").read_text())
        self.assertEqual((z["code"], z["simulated"], z["jobs"][0]), ([trial.plays_hash()], True, z["jobs"][1]))
        self.assertGreater(z["P 16"]["before"]["stopped"], .5 * z["P 16"]["before"]["healthy"])
        for P in ("P 32", "P 16"):
            now = z[P]["now"]
            self.assertGreaterEqual(now["healthy"], 100)
            self.assertEqual(now["stopped"], 0, now["by"])
            self.assertLess(now["followed_after_s"][3], run.LET_GO_S - 1.)
            self.assertLess(now["forearm_swings_mm"][3], 20.)
            self.assertLess(now["fingertip_swings_mm"][3], 35.)
            for kind in ("frozen", "flickers by 1", "flickers by 2", "creeps", "freezes"):
                self.assertGreaterEqual(now[kind]["runs"], 60)
                self.assertEqual(now[kind]["motion_began"], 0, kind)
            for stage in shake.STAGES:                      # an encoder that freezes later on: noticed within seconds in every stage
                x = z[P]["stages"]["now"][stage]
                self.assertGreaterEqual(x["runs"], 20, stage)
                self.assertLess(x["after_s"][3], self.soon(stage), stage)
                self.assertNotIn("key", x["stopped_by"], stage)
            self.assertLess(z[P]["slow"]["stands_s"], .8 * robot.Limits.numb[1])
        self.assertTrue(any(x["over_3_s"] for P in ("P 32", "P 16") for x in z[P]["stages"]["without"].values()))       # as it was before anybody counted how long a reading stands still
        sources = json.loads((HERE / "sources.json").read_text())["servo loop"]
        self.assertTrue(all(x["url"].startswith("https://") and x["kind"] and x["source"] for x in sources["measured"] + sources["arm"]))
        self.assertGreater(len(sources["guesses"]), 3)

    def test_the_pairs_were_counted(self):
        """arm/results/alike.json: the same made-up arms with the program of a28ed60 and with this one. It stops no more healthy arms, finds every encoder whose last digits jump by 3 or 4 ticks, and one that freezes in the first
        two seconds sooner. One that creeps away is found sooner too since 27 December 2026 (robot.Limits.away)"""
        z = json.loads((HERE / "results" / "alike.json").read_text())
        self.assertEqual((z["code"], z["simulated"], z["jobs"][0]), ([trial.plays_hash()], True, z["jobs"][1]))
        both = lambda name, key: [sum(z[name][P][when][key] for P in ("P 32", "P 16")) for when in ("before", "now")]
        self.assertEqual((both("start", "runs"), both("start, friction 2", "runs")), ([120, 120], [200, 200]))
        for name in ("start", "start, friction 2", "slow"):
            before, now = both(name, "stopped")
            self.assertLessEqual(now, before, name)
        for kind in ("flickers by 3", "flickers by 4", "frozen", "early", "creeps"):
            name = f"sick, {kind}"
            self.assertEqual(both(name, "stopped")[1], both(name, "runs")[1], kind)
        for kind in ("flickers by 3", "flickers by 4"):
            before, now = both(f"sick, {kind}", "stopped")
            self.assertLess(before, .3 * now)
            for moment in ("hold", "move:0"):
                self.assertLess(max(z[f"roll, {kind}, {moment}"][P]["now"]["turned_deg"][3] for P in ("P 32", "P 16")), 45.)       # before it was half a turn
        for kind, share in (("early", .2), ("creeps", .25)):              # 1 of 72 against 14, 9 of 72 against 42
            before, now = both(f"sick, {kind}", "over_200_mm")
            self.assertLess(now, share * before, kind)

    def soon(self, stage):
        """s after which an encoder that froze in this stage must have stopped the arm, with a few cycles on top. In the feeling descent nothing may tremble, and it takes so long at the most"""
        return robot.Limits.numb[2 if stage in ("hold", "back", "go", "end") else 1] + .15 + (2. * player.FEEL_M / player.FEEL_SPEED if stage == "+feel table" else 0.)

    def test_a_number_that_creeps_away_ends_the_hold_soon(self):
        """robot.Limits.away: an encoder whose number runs off by itself while the arm holds its first pose. An arm that is stiff all over is not taken for one"""
        go = {"Enter starts the motion now": (3., "enter")}
        for arm, k, gain in ((113412, 0, 16.), (113415, 1, 32.), (113416, 4, 16.)):
            with self.subTest(arm=arm, encoder=k + 1, P=gain):
                x, _ = firm.attempt(arm, shake.sick("creeps", k), gears=dict(gain=gain), first=True, keys=go, until="to start")
                self.assertEqual((x["rule"], x["began"]), ("frozen", False))
                self.assertIn(f"the number of servo {k + 1} runs away from its goal", x["detail"])
                self.assertLess(x["after_s"], 2.)
                self.assertLess(x["ran_mm"], 200.)
        x, _ = firm.attempt(113412, gears=dict(gain=16., friction_scale=2.), first=True, keys=go, until="to start")
        self.assertEqual(x["rule"], "key")

    def test_an_encoder_that_freezes_is_noticed_in_every_stage(self):
        """Each of the six in each stage, at both P values: within 2.5 s, or 4 in the holds before and after the motion, where a hand may be at the arm. A motion that breaks off may end in that hold."""
        for k in range(6):
            for n, stage in enumerate(shake.STAGES):
                gain = (32., 16.)[(k + n) % 2]
                with self.subTest(encoder=k + 1, stage=stage, P=gain):
                    x, = shake.freezes(100098, gain, k, stages=(stage,))
                    self.assertTrue(x["came"])
                    self.assertIn(x["rule"], ("frozen", "stuck", "follow", "load"))
                    self.assertLess(x["after_s"], self.soon(stage))

    def test_an_encoder_that_froze_was_noticed_late(self):
        """Its servo pushes so hard that nothing trembles any more. Until somebody counted how long a reading stands still, that hid it for up to 34 s, while the joint turned on"""
        for a, k, stage in ((100098, 3, "back"), (100096, 4, "to start"), (100097, 3, "hold")):
            with self.subTest(arm=a, encoder=k + 1, stage=stage):
                (now,), (before,) = (shake.freezes(a, 16., k, limits, (stage,)) for limits in (robot.Limits(), shake.WITHOUT))
                self.assertGreater(before["after_s"], 6.)
                self.assertEqual(now["rule"], "frozen")
                self.assertLess(now["after_s"], 2.7)

    def test_a_joint_that_pushes_hard_hides_no_other(self):
        """While one joint pushes hard, the arm stands still: its fingers may stand on something. But each of the others is asked for a sign of life about once a second and gives it, and the one that pushes gets no more than Limits.numb"""
        for phase, k in (("close", 1), ("hold", 2)):
            with self.subTest(phase):
                a, bus, q0 = ready()
                c = lambda: dataclasses.replace(command(a, q0), phase=phase)
                while a.clock() < 4.:
                    a.step(c())
                self.assertTrue((a.proved >= a.limits.proven[1]).all(), a.proved)
                a.leaning = lambda: np.where(np.arange(6) == k, a.touch + .02, 0.)
                worst, t = np.zeros(6), a.clock()
                with self.assertRaises(api.Stopped) as s:
                    while a.clock() < t + 6.:
                        a.step(c())
                        worst = np.maximum(worst, a.numb)
                self.assertRegex(str(s.exception), f"servo {k + 1} has read the same place for .* and reports load")
                self.assertAlmostEqual(a.clock() - t, a.limits.numb[2 if phase == "hold" else 1], delta=.4)
                others = np.delete(worst, k)
                self.assertTrue(((others > a.limits.numb[0]) & (others < 1.6)).all(), worst)

    def test_the_trembling_leaves_the_fingertips_where_they_are(self):
        a, bus, q0 = ready()
        k, off, wide = trial.kinematics("stock"), [], []

        def tip(q):
            p, R = k.fk(q)
            return 1e3 * (p + k.finger[1] * R[:, 0])
        for _ in range(80):
            a.step(command(a, q0))
            off.append(tip(np.array(q0) + a.shook) - tip(q0))
            wide.append(np.abs(a.shook))
        self.assertLess(np.abs(off)[:, 2].max(), .4)        # mm, in height: every joint moves by at least 0.7 degrees, and alone the shoulder would move it by 2.8
        self.assertLess(np.linalg.norm(off, axis=1).max(), 1.5)
        self.assertTrue((np.max(wide, axis=0) > .009).all())
        a.step(api.Command(t=0., q={"a": np.array(q0)}, jaw={"a": api.Grip(.04)}, phase="+feel table"))
        for _ in range(6):
            a.step(api.Command(t=0., q={"a": np.array(q0)}, jaw={"a": api.Grip(.04)}, phase="+feel table"))
        self.assertEqual(np.abs(a.shook).max(), 0.)         # not while it listens to its loads

    def test_sag_is_corrected_while_the_arm_trembles(self):
        """The trembling begins before the goals have been trimmed. When the trim then stood still, the hand came down 3 mm lower than planned and pressed the spoon on the table with 15 to 19 N."""
        a, bus, q0 = ready()
        seen = []
        for i in range(140):
            a.step(command(a, q0))
            seen.append(a.reading.q["a"] - q0)
        self.assertTrue((a.gate == 1.).all())
        mean = np.abs(np.mean(seen[-28:], axis=0))
        self.assertLess(mean.max(), .0035, mean)            # rad; one tick is 0.0015

    STEPS = dict(silent=5, frozen=25, stuck=25, same=30, lying=30, late=1, key=1, command=1)       # until a rule of arm/robot.py has spoken at the latest; 3 for the others

    def test_danger_cuts_and_doubt_holds_still(self):
        """Every rule of the table, on an arm whose tip hangs 150 mm above the table. "weighed" is tested with the weighing itself."""
        self.assertEqual(set(watch.CAUSES), set(robot.RULES))
        kin = trial.kinematics("stock")
        for rule, (does, reason, why) in robot.RULES.items():
            if rule == "weighed":
                continue
            most = self.STEPS.get(rule, 3)
            with self.subTest(rule):
                self.assertTrue(does in ("cut", "hold") and reason in api.STOPS and why)
                a, bus, q0 = ready(tell=(said := []).append)
                for _ in range(40):
                    a.step(command(a, q0))
                wait, z = a.wait_for_hand, []
                high = lambda: kin.fk(bus.d.qpos[bus.qa[:6]])[0][2]
                a.wait_for_hand = lambda *x: (z.append(high()), wait(*x))
                watch.CAUSES[rule](bus, a)
                n, t = 0, a.clock()
                z.append(high())
                with self.assertRaises(api.Stopped) as s:
                    for n in range(1, most + 1):
                        a.step(command(a, np.array(q0) + ([.012 * n, 0., 0., 0., 0., 0.] if rule == "stuck" else 0.)))
                self.assertEqual(a.rule, rule, s.exception)
                self.assertEqual((s.exception.reason, s.exception.torque_cut), (reason, None if rule == "silent" else True), s.exception)
                self.assertFalse(bus.on)
                self.assertEqual(a.held_at is not None, does == "hold")
                if does == "hold":
                    self.assertGreater(a.stopped_at - a.held_at, a.comes)           # torque stayed on until the hand came
                    self.assertLess(a.held_at - t, 1.3)
                    self.assertIn("HOLDS STILL", said[-1])
                    self.assertLess(z[-1] - high(), .012)                           # and it has not fallen
                bus.clock.sleep(1.), bus.advance()
                self.assertGreater(z[-1] - high(), .05)                             # without a hand it does now

    def test_danger_while_it_holds_still(self):
        """Holding keeps every other rule on, and a key lets go."""
        for name, act, reason, words in (("overload", lambda a, b: b.inject_fault("overload", [2]), "overload", "while the arm held still because"), ("key", lambda a, b: a.key(), "bad_reading", "no load reading has changed"),
                                         ("frozen encoder", lambda a, b: b.stick([3]), "overload", "encoder is stuck"), ("late", lambda a, b: a.clock.sleep(.6), "deadman", "no command")):
            with self.subTest(name):
                a, bus, q0 = ready()
                a.comes = None                              # nobody but a key ends it
                for _ in range(40):
                    a.step(command(a, q0))
                bus.unloaded, cycle, seen = True, a._cycle, []

                def watched(c):
                    if a.held_at is not None:
                        seen.append((a.clock(), a.goal.copy()))
                        if len(seen) == 30:
                            act(a, bus)
                    return cycle(c)
                a._cycle = watched

                def go():
                    for _ in range(60):
                        a.step(command(a, q0))
                e = self.stops(a, reason, go)
                self.assertIn(words, e.detail)
                self.assertLess(a.stopped_at - seen[29][0], 1.5 if name == "frozen encoder" else .7)
                self.assertTrue(all(np.array_equal(g, seen[0][1]) for _, g in seen))       # the goals stay where they were frozen

    def test_one_cycle_whatever_the_servos_need(self):
        """From reading to reading 40 ms, and longer only if the servos answer more slowly. What they need is known before torque comes on."""
        for read_ms, cycle in ((3., 40.), (18., 40.), (36., 40.), (55., 58.)):
            a, bus, q0 = ready(dict(read_ms=read_ms))
            t = [a.step(command(a, q0)).t for _ in range(30)]
            self.assertAlmostEqual(1e3 * np.median(np.diff(t)), cycle, delta=.6)
            self.assertAlmostEqual(a.cycle["read_ms"], read_ms, delta=.6)
            self.assertEqual(a.beat_ms()[0], round(1e3 * np.median(np.diff(t)), 1))
        a, bus, q0 = arm(dict(read_ms=90.))
        a.connect()
        self.assertIn("one round of the program would last 94 ms", str(self.stops(a, "internal", a.enable)))
        self.assertFalse(bus.on)
        self.assertEqual(sum(e["event"] == "torque" and e["on"] for e in bus.events()) if hasattr(bus, "events") else 0, 0)

    def test_a_laptop_that_gets_slow_on_the_way_is_told_but_stops_nothing(self):
        """In pkg4-fault50 the laptop took 110 to 230 ms per round for half a minute, five times in a quarter of an hour. A stop would only have made the arm fall."""
        a, bus, q0 = ready()
        read, goal = a.link.read_state, q0.copy()
        for n in range(150):
            if n == 60:
                self.assertEqual(run.slow(a.beat_ms()), "")
                a.link.read_state = lambda ids: (a.sleep(.17), read(ids))[1]
            goal[0] += .002 * (90 < n)
            a.step(command(a, goal))
        self.assertGreater(a.beat_ms()[2], 180.)
        self.assertIn("The laptop was too slow for a while", run.slow(a.beat_ms()))
        self.assertEqual(run.slow([40., 66., 180.]), "")
        self.assertEqual(run.slow(None), "")

    def test_good_tries_are_not_stopped(self):
        """The small version of pkg4-pace50 (arm.watch jobs pace), on arms of its own: not one needless stop allowed in 9 tries at three cycles, with load readings that scatter by up to 0.05 of full scale. Only the load limit
        may speak where a servo really gave more than 0.4 of its voltage: the first of these arms at 61 ms has large servos hardly stronger than their data sheet promises (10.2 N m), and those come near the limit of 0.5 when the arm reaches out."""
        stopped = []
        for ms, arms in ((36., (75901,)), (43., (75902,)), (61., (75903,))):
            got = watch.job(dict(arms=list(arms), tries=3, objects=list(trial.OBJECTS), cycle_ms=ms, noise=watch.NOISE))["rows"]
            stopped += [(ms, r["object"], r["detail"]) for r in got if r["stop"] != "done" and r["pushed"] < (.4 if r["rule"] == "load" else robot.Limits.max_load)]
            self.assertEqual({r["cycle_ms"][0] for r in got}, {max(ms, 40.) if ms > 40. else ms})
        self.assertEqual(stopped, [])

    def test_rules_count_seconds(self):
        """The same faults at cycles from 27 to 66 ms: found after the same time, give or take the cycle itself, and never on one reading. A joint that stops
        following first gets a wider trembling (Limits.grows), so an encoder that freezes in a rest is found after up to 1.4 s; before servos were drawn as others measured them it was 1.0."""
        for ms in (27., 40., 66.):
            for rule, least, most in (("load", .05, .11), ("silent", .12, .2), ("frozen", .3, 1.4), ("same", .8, 1.3)):
                with self.subTest(rule, ms=ms):
                    a, bus, q0 = ready(dict(read_ms=ms - 3. if ms > 40. else 15.), limits=robot.Limits(period_s=min(.040, 1e-3 * ms), cycle_s=(0., 1.)))
                    for _ in range(int(2400 / ms)):
                        a.step(command(a, q0))
                    watch.CAUSES[rule](bus, a)
                    t, n = a.reading.t + a.t0, 0
                    with self.assertRaises(api.Stopped):
                        for n in range(1, 80):
                            a.step(command(a, q0))
                    self.assertGreaterEqual(n, 2)
                    took = (a.held_at or a.stopped_at) - t
                    self.assertTrue(least <= took <= most + 2e-3 * ms, took)

    def test_a_laptop_that_slept_and_a_dead_thermometer(self):
        a, bus, q0 = ready()
        a.step(command(a, q0))
        a.asleep = lambda: .15                              # clocks set right by a little are no sleep
        a.step(command(a, q0))
        a.asleep = lambda: 40.
        n = a.writes
        self.assertIn("slept for 40 s", str(self.stops(a, "deadman", lambda: a.step(command(a, q0)))))
        self.assertEqual(a.writes, n)                       # not one goal more
        a, bus, q0 = ready()
        bus.cold = {3}
        a.step(command(a, q0))
        self.assertIn("servos [3]", str(self.stops(a, "bad_reading", lambda: a.step(command(a, q0)))))
        a, bus, q0 = arm()                                  # and with torque still off
        bus.cold = {3}
        self.stops(a, "bad_reading", lambda: (a.connect(), a.enable()))

    def test_a_joint_that_does_not_follow(self):
        """Seen without any load reading: a deaf servo, or one that reports no load."""
        a, bus, q0 = ready()
        bus.deaf = True
        far = np.array(q0) + [.08, 0., 0., 0., 0., 0.]

        def go():
            for _ in range(60):
                a.step(command(a, far))
        self.assertIn("servo 1 reads the same place while its goal moved 0.08 rad", str(self.stops(a, "overload", go)))

    def test_no_goal_can_follow_the_stop_key(self):
        a, bus, q0 = ready()
        a.key()
        self.assertFalse(bus.on)
        n = a.writes
        self.stops(a, "owner_key", lambda: a.step(command(a, q0)))
        with self.assertRaises(link.LinkError):
            a.link.write_targets([])
        self.assertEqual(a.writes, n)

    def test_late_controller_is_a_dead_man(self):
        a, bus, q0 = ready()
        a.clock.t += .5
        self.stops(a, "deadman", lambda: a.step(command(a, q0)))

    def test_a_stop_is_latched_and_nothing_reconnects(self):
        a, bus, q0 = ready()
        asked = []
        a.link.request, ask = lambda op, **kw: asked.append(op) or ask(op, **kw), a.link.request
        a.stop("overload", "test")
        for act in (lambda: a.step(command(a, q0)), a.enable, a.connect, a.connect_only):
            self.stops(a, "overload", act)
        a.stop("done")
        self.assertEqual(a.why[0], "overload")
        self.assertEqual(asked, ["estop"])

    def test_goals_move_no_faster_than_the_cap(self):
        a, bus, q0 = ready()
        far = np.array(q0) + [.5, 0., 0., 0., 0., 0.]
        first, before = a.goal[0], a.clock()
        for _ in range(10):
            a.step(command(a, far))
        self.assertLessEqual(a.goal[0] - first, a.limits.max_speed * (a.clock() - before) + 1e-9)

    def test_load_limit_must_be_under_the_torque_limit(self):
        with self.assertRaises(ValueError):
            arm(limits=robot.Limits(max_load=.7))

    def test_a_slow_bus_still_works(self):
        """As slow as the arm accepts. Slower ones get no torque: test_one_cycle_whatever_the_servos_need"""
        c = player.make(AT, robot.spec_for(CONFIG), {"a": trial.kinematics("stock")})
        a, bus, _ = arm(dict(read_ms=60.))
        self.assertEqual(play.run(a, c), "done", a.why)
        bus.advance()
        self.assertTrue(trial.judge("block", list(bus.rows), AT["goal"])[0])

    def test_a_late_servo_still_closes_the_jaw(self):
        """It closes slowly, but a slow jaw is not a stopped one, and it does not hit a hard rim beyond the load limit."""
        for test in (TEST, dict(object="plate", pick="P4", goal="P4", turn=0)):
            for c in ({}, dict(delay_ms=120.)):
                r = trial.run(test, CONFIG, c, 1)
                self.assertTrue(r["delivered"], (test, c, r["metrics"]))

    def test_a_jaw_still_open_is_not_a_grip(self):
        p = player.make(AT, robot.spec_for(CONFIG), {"a": trial.kinematics("stock")})
        shut = next(s for s in p.segs if s.phase == "close")
        q0 = player.home(trial.kinematics("stock"))
        for mm, outcome in ((shut.width * 1e3 + 1., None), (shut.width * 1e3 + 20., "missed"), (2., "missed")):
            p.k, p.outcome = p.segs.index(shut), None
            p.finished(shut, mock.Mock(jaw={"a": 1e-3 * mm}, q={"a": q0}))
            self.assertEqual(p.outcome, outcome)

    def test_the_owner_s_try_holds_the_arm_until_a_key(self):
        """The path of a real try, on the mock: guided start, torque while the arm is held, Enter, the weighing, the motion, hold at the end, log."""
        a, bus, q0 = arm()
        bus.hand = True
        with tempfile.TemporaryDirectory() as tmp, Owner_s_hands(a) as owner, contextlib.redirect_stdout(io.StringIO()) as out:
            why, c, told, went = run.real_try(a, TEST, trial.nominal_sheet(), AT, tmp, "p1-block-03", ask=lambda s: "phone empty" if "film" in s else "")
            rows = record.read_stream(Path(tmp) / "p1-block-03.jsonl")
            self.assertEqual(run.free_id(tmp, "p1-block-03"), "p1-block-03b")       # had it broken off, the next one has its own id
            self.assertEqual(rows[0]["loop"]["2"][0], a.loop[2][0])                 # what the servos said of how hard they hold
        said = owner.said
        self.assertTrue(went)
        self.assertIn("\np1-block-03\n", out.getvalue())
        self.assertEqual((told["trial"], told["film"]), ("p1-block-03", "skipped: phone empty"))
        self.assertEqual({k: rows[0][k] for k in ("trial", "film", "started_at")}, {k: told[k] for k in ("trial", "film", "started_at")})
        self.assertLess(datetime.datetime.fromisoformat(told["started_at"]), datetime.datetime.fromisoformat(told["ended_at"]))
        self.assertEqual((why, c.outcome, a.why[0], a.why[2]), ("done", "finished", "owner_key", True))
        self.assertEqual((rows[-1]["kind"], rows[-1]["began"]), ("end", True))
        self.assertEqual([x["name"] for x in rows if x["kind"] == "mark"][:5], ["hold", "to start", "weigh", "lean back", "weigh again"])
        self.assertEqual(set(told["proof"]["scales"]), {"2", "3", "4", "5"})
        self.assertTrue(.7 < told["proof"]["load_per_lag"] < 1.4, told["proof"])
        self.assertFalse(bus.on)
        self.assertRegex(said[0], "raise the upper arm by 35 degrees")         # where they took it
        self.assertEqual([s.split(".")[0].strip() for s in said[1:]], ["THERE", "Torque is on and the arm holds itself, trembling on purpose: a little at first, and more in a joint that does not move yet", "Enter starts the motion now", "The motion is over and the arm holds its pose, trembling a little on purpose", "Stopped: done, stop key"])

    def test_the_calibration_motion_has_the_stop_key_too(self):
        """``calibrate excite`` as the owner starts it, on the mock: a key in the middle stops the arm and half a log is put aside."""
        a, bus, q0 = arm()
        bus.hand = True
        step, n = calibrate.Excite.step, []

        def press(self, reading):
            n.append(1)
            if len(n) == 100:
                owner.press(b" ")
                time.sleep(.15)
            return step(self, reading)

        @contextlib.contextmanager
        def owner_arm(url, flag):
            yield a
        with tempfile.TemporaryDirectory() as tmp, Owner_s_hands(a) as owner, \
                mock.patch.object(run, "owner_arm", owner_arm), mock.patch.object(calibrate.Excite, "step", press), mock.patch("sys.argv", ["", "excite", tmp]), \
                mock.patch("builtins.input", lambda s: ""), contextlib.redirect_stdout(io.StringIO()) as said:
            calibrate.main()
            log = next(Path(tmp).glob("*-excite-00.jsonl"))
            self.assertEqual(record.read_stream(log)[0]["film"], f"{log.stem}.mp4")
            self.assertIsNone(fit.finished(Path(tmp)))      # half a log is not for the fit
        self.assertEqual((len(n), a.why[0], a.why[2], bus.on), (100, "owner_key", True, False))
        self.assertEqual(said.getvalue().strip().splitlines()[-1], "The motion broke off. Run it again.")


class Logs(unittest.TestCase):
    """What a program or a power supply that went at the wrong moment leaves behind."""

    def test_a_line_that_breaks_off(self):
        with tempfile.TemporaryDirectory() as tmp:
            path, said = Path(tmp) / "x.jsonl", []
            for n in range(3):
                record.append(path, dict(n=n))
            self.assertEqual((record.lines(path, said.append), said), ([dict(n=0), dict(n=1), dict(n=2)], []))
            path.write_text(path.read_text() + '\n{"n": 3, "tim')         # a blank line, and half a row
            self.assertEqual([r["n"] for r in record.lines(path, said.append)], [0, 1, 2])
            self.assertEqual(said, [f"{path}: line 5 breaks off in the middle and is left out. The other 3 are used."])
            record.append(path, dict(n=4))                              # not glued to the half row
            self.assertEqual([r["n"] for r in record.lines(path, said.append)], [0, 1, 2, 4])
            path.write_text('{"n": 0}')                                 # a whole row without its line end
            record.append(path, dict(n=1))
            self.assertEqual([r["n"] for r in record.lines(path, self.fail)], [0, 1])

    def test_a_run_that_breaks_off_can_still_be_read(self):
        with tempfile.TemporaryDirectory() as tmp:
            path, said = Path(tmp) / "run.jsonl", []
            trial.run(TEST, CONFIG, {}, 1, stream=path)
            whole = record.read_stream(path)
            text = path.read_text()
            path.write_text(text[:len(text) // 2])
            rows = record.read_stream(path, said.append)
            self.assertEqual(rows, whole[:len(rows)])
            self.assertEqual(len(said), 1)
            self.assertGreater(replay.replay(rows)["readings"], 100)
            path.write_text(text.split("\n")[0][:80])
            with self.assertRaisesRegex(ValueError, "first line is not whole"):
                record.read_stream(path, said.append)

    def touch_log(self, tmp, labels=("P1L", "P1R")):
        q, _ = calibrate.hidden_touches(dict(play_mrad=6.), 1)
        path = Path(tmp) / "touches.jsonl"
        calibrate.write_touch_log(path, {k: q[k] for k in labels}, CONFIG.profile, arm="left", sheet="grid", tool=fit.TOOL.name)
        return path

    def go_on(self, path, labels):
        """The owner starts the touches again -> (labels with a touch in the end, what they read)"""
        a, _, _ = arm()
        a.connect()
        said = []
        with mock.patch("sys.stdout", io.StringIO()) as out:
            calibrate.touches(a, path, labels=labels, ask=lambda s: "", tell=said.append)
        return sorted(calibrate.load_touches(path)["q"]), " ".join(said) + out.getvalue()

    def test_touches_go_on_after_half_a_line(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = self.touch_log(tmp)
            text = path.read_text().rstrip("\n")
            path.write_text(text[:-40])                                 # the second touch is only half there
            have, said = self.go_on(path, ["P1L", "P1R", "P2L"])
            self.assertEqual(have, ["P1L", "P1R", "P2L"])
            self.assertIn("breaks off in the middle", said)
            self.assertIn("1 of 3 are there already", said)

    def test_a_first_line_without_its_end_is_not_spoiled(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = self.touch_log(tmp)
            path.write_text(path.read_text().split("\n")[0])            # the header is whole, its line end is not
            have, said = self.go_on(path, ["P1L", "P1R"])
            self.assertEqual(have, ["P1L", "P1R"])
            self.assertNotIn("breaks off", said)
            path.write_text(path.read_text()[:60])                      # half a header: no touch can be lost with it
            have, said = self.go_on(path, ["P1L"])
            self.assertEqual(have, ["P1L"])
            self.assertIn("broke off in its first line", said)
            self.assertEqual(len(list(Path(tmp).glob("touches-broken-*.txt"))), 1)

    def test_tries_after_half_a_line(self):
        """A record that broke off is no try: the owner reads which line is lost, and the next record stands on a line of its own."""
        row = lambda n: dict(request=dict(set="p1", task="block", index=n), hashes=dict(prediction="x"), delivered=True)
        with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()) as said:
            path = Path(tmp) / "tries.jsonl"
            record.append(path, row(0))
            with open(path, "a") as f:
                f.write(json.dumps(row(1))[:30])
            self.assertEqual(len(run.tries(tmp, "p1.json", "block")[1]), 1)
            record.append(path, row(1))
            self.assertEqual(len(run.tries(tmp, "p1.json", "block")[1]), 2)
        self.assertIn("line 2 breaks off", said.getvalue())

    def test_the_log_knows_when_the_torque_went_off(self):
        """An arm whose bridge needs 27 ms to act on a stop, as one did on the wall clock (up to 21 mm at the fingertip). The log holds that moment, and the replay keeps the last goal until then."""
        a, bus, q0 = arm()
        ask, act, offs = a.link.request, bus.set_torque, []
        a.link.request = lambda op, **kw: (a.clock.sleep(.027) if op == "estop" else None, ask(op, **kw))[1]
        bus.set_torque = lambda on, ids: (offs.append(None if on else a.clock() - a.t0), act(on, ids))[1]
        c, n = calibrate.Excite(a.spec, q0), []
        step = c.step
        c.step = lambda r: (n.append(1), bus.inject_fault("overload", [2]) if len(n) == 150 else None, step(r))[2]
        with tempfile.TemporaryDirectory() as tmp:
            log = trial.ArmStream(Path(tmp) / "x.jsonl", trial.header(a, "test"), a)
            why = play.run(a, c, log)
            log.end(a.reading.t, outcome=c.outcome, stop=why)
            rows = record.read_stream(Path(tmp) / "x.jsonl")
        end, last = rows[-1], [r for r in rows if r["kind"] == "read"][-1]
        self.assertEqual((why, end["held_still"]), ("overload", None))
        self.assertAlmostEqual(end["torque_off"], next(t for t in offs if t), delta=.0001)
        self.assertGreater(end["torque_off"] - last["t"], .026)
        at, real = [], simbus.SimBus.set_torque
        with mock.patch.object(simbus.SimBus, "set_torque", lambda bus, on, ids: (at.append((bus.clock(), on)), real(bus, on, ids))[1]):
            replay.replay(rows)
        self.assertEqual(at[-1], (end["torque_off"], False))


class Wire:
    """A transport with prepared answers."""

    def __init__(self, *answers):
        self.answers, self.sent = list(answers), []

    def send(self, text):
        self.sent.append(json.loads(text))

    def recv(self, timeout):
        x = self.answers.pop(0) if self.answers else TimeoutError()
        if isinstance(x, Exception):
            raise x
        return json.dumps(dict(dict(reqId=self.sent[-1]["reqId"], bridge=dict(protocolVersion=4)), **x))

    def close(self):
        pass


class Answers(unittest.TestCase):
    def test_reasons(self):
        for answer, reason, refused in ((TimeoutError(), "bus_hang", False), (ConnectionResetError(), "disconnect", False), (EOFError(), "disconnect", False),
                                        (dict(ok=False, error="mock bus error"), "bus_error", True),
                                        (dict(ok=False, error="safety tripped: overheat: servo 3"), "overtemp", False),
                                        (dict(event="safety_estop", reason="command watchdog: no targets for 460ms"), "deadman", False),
                                        (dict(event="safety_estop", reason="overload: servo 2 load 0.95"), "overload", False)):
            wire = link.Link("", "", transport=Wire(dict(ok=True), answer))
            with self.assertRaises(link.LinkError) as e:
                wire.read_state([1])
            self.assertEqual((e.exception.reason, e.exception.refused), (reason, refused))

    def test_a_pushed_stop_is_not_taken_for_the_answer_to_our_own(self):
        wire = link.Link("", "", transport=Wire(dict(ok=True), dict(event="safety_estop", reason="overload: x"), dict(ok=False, error="bus failed")))
        with self.assertRaises(link.LinkError) as e:
            wire.request("estop")
        self.assertTrue(e.exception.refused)


class Owner(unittest.TestCase):
    def real(self, **kw):
        return setup.check(dict(dict(port="/dev/ttyACM0", labels_read=True, base_fixed=True, profile=dict(setup.mock_profile(), calibrated=True)), **kw))

    def test_nothing_about_the_built_arm_has_a_default(self):
        for k in setup.ASK:
            c = dict(port="x", labels_read=True, base_fixed=True, profile={})
            del c[k]
            with self.assertRaisesRegex(setup.Refused, k):
                setup.check(c)
        with self.assertRaises(setup.Refused):
            setup.owner_config("/nonexistent/arm.json")
        with self.assertRaisesRegex(setup.Refused, "base"):     # and it stays off until the owner has said the base is fixed
            self.real(base_fixed=False)
        for word in (False, "yes", 1):
            with self.assertRaisesRegex(setup.Refused, "power supply stays off until all labels are read"):
                self.real(labels_read=word)
        self.assertTrue(setup.check(dict(port="mock", base_fixed=True, profile={})).labels_read)        # a mock arm has no labels
        self.assertEqual({setup.mock_config().jaw, self.real().jaw}, {"stock"})

    def checked(self, tmp, **wrong):
        """The joint check of a mock arm whose servos were mounted off by up to 5 degrees, with a person's answers. wrong: joint that turns the other way, gap."""
        answers, said = iter(["forty", str(wrong.get("gap", "45,3"))]), []
        with calibrate.mock_owner(dict(zero_mrad=90.), clock=link.Clock()) as (a, hands):
            hands.ask = lambda text: next(answers) if "in mm" in text or "In mm" in text else "n" if "do this joint again" in text else ""
            hands.backwards = wrong.get("backwards")
            a.connect_only()
            out = calibrate.check_joints(a, Path(tmp) / "joints.json", hands, said.append)
            return out, said, hands.bus.zero

    def test_the_config_grows_without_an_editor(self):
        """setup asks for the labels, port and base, the joint check and the fit add their files, and torque waits for all of them. Nothing is opened."""
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            own, ports = tmp / "private" / "arm.json", [Path("/dev/ttyACM98"), Path("/dev/ttyACM99")]
            quiet, asked = contextlib.redirect_stdout(io.StringIO()), []
            with mock.patch.object(setup, "OWNER", own), mock.patch.object(run, "ports", lambda: ports), quiet:
                with mock.patch.object(setup, "agent_near", lambda env: "an agent above it"), self.assertRaisesRegex(setup.Refused, "for the owner"):
                    run.first_words(ask=lambda s: self.fail("asked an agent"))
                with mock.patch.object(setup, "agent_near", lambda env: None):
                    for no in ("no", "", "y"):              # one label that says something else: the port is not even looked for
                        with mock.patch.object(run, "ports", lambda: self.fail("went on")), self.assertRaisesRegex(setup.Refused, "The power supply stays off, .* Show an agent a photo"):
                            run.first_words(ask=lambda s: asked.append(s) or no)
                    self.assertTrue(all("all eight, seven servos and the supply" in s for s in asked))
                    with self.assertRaisesRegex(setup.Refused, "Fix the base first"):
                        run.first_words(ask=lambda s: "2" if "Number" in s else "yes" if "all eight" in s else "no")
                    self.assertFalse(own.exists())
                    asked.clear()
                    with contextlib.redirect_stdout(io.StringIO()) as out:
                        run.first_words(ask=lambda s: asked.append(s) or ("2" if "Number" in s else "yes"))
                    self.assertEqual(["all eight" in s for s in asked], [True, False, False])          # the labels first, while the supply is off
                    self.assertTrue(all(x in out.getvalue() for x in setup.LABELS))
                    self.assertLess(out.getvalue().index("supply still off"), out.getvalue().index("may be switched on now"))
                    self.assertIn("ttyACM99", asked[-1])
                    self.assertEqual(json.loads(own.read_text()), dict(profile="new", labels_read=True, base_fixed=True, port="/dev/ttyACM99"))
                    asked.clear()
                    run.first_words(ask=lambda s: asked.append(s) or ("2" if "Number" in s else "yes"))
                    self.assertFalse(any("all eight" in s for s in asked))              # said once, it stands
                    new = setup.owner_config(own)
                    with self.assertRaisesRegex(setup.Refused, "only set by eye"):
                        setup.guard_motion(new)
                    (tmp / "cal1").mkdir()
                    good, *_ = self.checked(tmp / "cal1")
                    setup.remember(profile=tmp / "cal1" / "profile-0.json", joints=tmp / "cal1" / "joints.json")
                    with self.assertRaisesRegex(setup.Refused, "only set by eye"):
                        setup.guard_motion(setup.owner_config(own))
                    (tmp / "cal1" / "profile.json").write_text(json.dumps(fit.corrected(json.loads((tmp / "cal1" / "profile-0.json").read_text()), {})))
                    setup.remember(profile=tmp / "cal1" / "profile.json")
                    setup.guard_motion(setup.owner_config(own))
                    del ports[1]
                    run.first_words(ask=lambda s: "yes")                    # another day, another port: the calibration stays
                    self.assertEqual(setup.owner_config(own).port, "/dev/ttyACM98")
                    self.assertTrue(setup.owner_config(own).joints["ok"])

    def test_no_torque_before_every_joint_was_seen_to_turn_right(self):
        with tempfile.TemporaryDirectory() as tmp:
            good, _, zero = self.checked(tmp)                       # "forty" is asked again, "45,3" is a number
            self.assertTrue(good["ok"], good)
            self.assertEqual(json.loads((Path(tmp) / "joints.json").read_text()), good)
            first = json.loads((Path(tmp) / "profile-0.json").read_text())
            for j, z in zip(first["joints"], zero):                 # the zeros nobody knew, found by the known poses
                self.assertAlmostEqual((j["zeroOffsetTicks"] - 2048) * j["sign"] / 651.9, z, delta=.012)
            self.assertEqual(fit.joint_check(tmp, dict(zero_ticks=None, unknown={}, measured={}))["zero_ticks"], dict(gripper=good["jaw"]["zero_ticks"]))
            bad, said, _ = self.checked(tmp, backwards=3)
            self.assertEqual([r["ok"] for r in bad["rows"]], [True] * 3 + [False] + [True] * 3)
            self.assertIn("servo 4", " ".join(said))
            self.assertFalse(self.checked(tmp, gap=48.3)[0]["ok"])
        with self.assertRaisesRegex(setup.Refused, "only set by eye"):
            setup.guard_motion(self.real(profile=first, joints=good))
        done = fit.corrected(first, {})
        for joints in (None, bad, dict(good, ok=False), dict(good, turns=[]), dict(good, format="arm-joints/1")):
            with self.assertRaisesRegex(setup.Refused, "joint check"):
                setup.guard_motion(self.real(profile=done, joints=joints))
        setup.guard_motion(self.real(profile=done, joints=good))

    def horns(self, tmp, deg):
        """The joint check of a mock arm whose horns sit so far from the drawing's place."""
        said = []
        with calibrate.mock_owner(dict(zero=np.radians(deg).tolist()), clock=link.Clock()) as (a, hands):
            hands.ask = lambda text: "45.3" if "in mm" in text else ""
            a.connect_only()
            return calibrate.check_joints(a, Path(tmp) / "joints.json", hands, said.append), " ".join(said), json.loads((Path(tmp) / "profile-0.json").read_text())

    def test_a_scale_that_ends_early_narrows_the_range(self):
        """Horns 27 and 28 degrees off: servos 2 and 6 end their scales inside the drawing's range. This arm gets a narrower one, and its plans keep to it."""
        with tempfile.TemporaryDirectory() as tmp:
            out, said, profile = self.horns(tmp, [8.7, -27., 2.8, 10.9, -1.1, -28.1])
        self.assertTrue(out["ok"], out)
        self.assertEqual((out["ends_of_scale"], sorted(out["own_range_deg"])), ({}, ["2", "6"]))
        self.assertIn("nothing to do", said)
        config = setup.check(dict(port="mock", base_fixed=True, profile=profile))
        spec = robot.spec_for(config)
        own = np.array([[j.lower, j.upper] for j in spec.arms["a"]])
        self.assertTrue((own[:, 0] >= K.limits()[:, 0]).all() and (own[:, 1] <= K.limits()[:, 1]).all())
        self.assertGreater(own[1, 0] - K.limits()[1, 0], .3)
        m = calibrate.mapping_from_profile(profile)
        for t in (TEST, dict(object="spoon", pick="P5", goal="P8", turn=90), predict.frozen("spoon")[0][1], predict.frozen("block")[0][3]):
            segs = player.plan(trial.place(t, trial.nominal_sheet()), spec, trial.kin_for(spec), feel=t["object"] == "spoon")
            for s in segs:
                self.assertTrue((s.path >= own[:, 0] - 1e-9).all() and (s.path <= own[:, 1] + 1e-9).all())
                ticks = np.array([[calibrate.robot.rad_to_ticks(x, k) for x, k in zip(q, m)] for q in s.path])
                self.assertTrue((ticks > 0).all() and (ticks < 4095).all())     # never across the end of a scale

    def test_the_wrist_turns_the_way_its_scale_allows(self):
        """The same grasp exists with the hand the other way round. Which one is taken follows from where this arm's servo 6 ends, or from the bound of our own (robot.Limits.roll), whichever comes first."""
        t = dict(object="spoon", pick="P5", goal="P8", turn=90)
        turned = {}
        for deg in (-60., 0., 60.):
            zeros = {str(i): 2048 for i in range(1, 8)}
            profile = setup.mock_profile()
            j = next(x for x in profile["joints"] if x["servoId"] == 6)
            j["zeroOffsetTicks"] = round(2048 + j["sign"] * np.radians(deg) * j["ticksPerRadian"])
            for bound in (robot.Limits.roll, np.pi):
                spec = robot.spec_for(setup.check(dict(port="mock", base_fixed=True, profile=profile)), robot.Limits(roll=bound))
                own = [spec.arms["a"][5].lower, spec.arms["a"][5].upper]
                roll = np.concatenate([s.path[:, 5] for s in player.plan(trial.place(t, trial.nominal_sheet()), spec, trial.kin_for(spec))])
                self.assertTrue(own[0] <= roll.min() and roll.max() <= own[1], (deg, own))
                self.assertLessEqual(max(-own[0], own[1]), bound)
            turned[deg] = own
        self.assertLess(turned[60.][1], turned[0.][1] - .8)
        self.assertGreater(turned[-60.][0], turned[0.][0] + .8)

    def test_the_joint_check_finds_an_encoder_with_a_wrong_scale(self):
        """An encoder that shows 30 or 50 percent of the way follows every goal, because its servo believes it: no trembling can find that. A hand that turns the joint by 15 degrees does, in step 5"""
        for share, k in ((30, 1), (50, 1), (50, 5)):
            with self.subTest(share=share, servo=k + 1), tempfile.TemporaryDirectory() as tmp:
                answers, said = iter(["45,3"] * 9), []
                with calibrate.mock_owner(dict(zero_mrad=90.), clock=link.Clock()) as (a, hands):
                    hands.ask = lambda text: next(answers) if "in mm" in text or "In mm" in text else "n" if "do this joint again" in text else ""
                    a.connect_only()
                    shake.sick(f"shows {share}", k)(hands.bus, np.random.default_rng(1))
                    out = calibrate.check_joints(a, Path(tmp) / "joints.json", hands, said.append)
                self.assertFalse(out["ok"])
                self.assertRegex(" ".join(said), f"WRONG: servo {k + 1} read")

    def test_the_tests_stay_inside_what_the_joint_check_asks_for(self):
        """An arm with nothing but the ranges of kin.NEED can still do its tests: every place of the block, and as many of the spoon as any arm."""
        need = np.radians([K.NEED[n] for n in K.JOINTS])
        profile = setup.mock_profile()
        spec, k = robot.spec_for(CONFIG), trial.kinematics("stock", tuple(map(tuple, need)))
        for kind in ("block", "spoon", "plate"):
            for t in predict.frozen(kind)[0][::4]:
                segs = player.plan(trial.place(t, trial.nominal_sheet()), spec, k, **({"feel": True} if kind == "spoon" else {}))
                self.assertTrue(all((s.path >= need[:, 0] - 1e-9).all() and (s.path <= need[:, 1] + 1e-9).all() for s in segs), t)
        self.assertEqual(K.short(profile), {})
        np.testing.assert_allclose(K.span(profile), K.limits())
        for where in ([.3], [.4]):
            with calibrate.mock_owner(dict(zero_mrad=0.), clock=link.Clock()) as (a, hands):
                for both in (False, True):
                    q = hands.on_table(where[0], both)
                    self.assertTrue((q[:6] >= need[:, 0]).all() and (q[:6] <= need[:, 1]).all(), np.degrees(q))

    def test_an_arm_that_cannot_do_the_tests_is_refused_with_words_that_help(self):
        with tempfile.TemporaryDirectory() as tmp:
            out, said, profile = self.horns(tmp, [0., 0., 0., 0., 0., -70.])
        self.assertFalse(out["ok"])
        self.assertEqual(list(out["ends_of_scale"]), ["6"])
        for words in ("Servo 6 ends its scale", "degrees inside the range", "once more in a new folder", "Change no number in a servo"):
            self.assertIn(words, said)
        with self.assertRaisesRegex(setup.Refused, "ends? (its|their) scale|scale"):
            setup.guard_motion(self.real(profile=dict(profile, zerosFrom="fit"), joints=dict(out, ok=True)))

    def test_nothing_is_built_on_a_failed_joint_check(self):
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(calibrate, "mock_owner", side_effect=AssertionError("connected")):
            for what, why in ((None, "No joint check"), (dict(ok=False), "did not pass")):
                if what:
                    (Path(tmp) / "joints.json").write_text(json.dumps(what))
                    (Path(tmp) / "MOCK").write_text("")
                with mock.patch("sys.argv", ["", "touch", tmp, "--mock"]), contextlib.redirect_stdout(io.StringIO()), self.assertRaisesRegex(setup.Refused, why):
                    calibrate.main()
                with self.assertRaisesRegex(setup.Refused, why):
                    calibrate.passed(tmp)
            r = subprocess.run([sys.executable, "-m", "arm.fit", tmp], capture_output=True, text=True, cwd=trial.HERE.parent, timeout=120)
            self.assertIn("did not pass", r.stderr)
            self.assertFalse((Path(tmp) / "fit.json").exists())

    def test_an_empty_log_is_no_log(self):
        """A program that broke off at once left an empty file, and the next start then died on it."""
        with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
            tmp = Path(tmp)
            (tmp / "touches.jsonl").write_text("")
            (tmp / "cal-excite-00.jsonl").write_text("")
            self.assertIsNone(fit.finished(tmp))
            fit.fit(tmp)
            self.assertIsNone(calibrate.kind_of(tmp / "cal-excite-00.jsonl"))
            with calibrate.mock_owner(clock=link.Clock()) as (a, hands):
                hands.ask = lambda s: "q" if s.strip().startswith("P2") else ""
                a.connect_only()
                n = calibrate.touches(a, tmp / "touches.jsonl", ask=hands, tell=lambda s: None)
                self.assertGreater(n, 0)
                self.assertEqual(calibrate.touches(a, tmp / "touches.jsonl", ask=lambda s: "q", tell=lambda s: None), n)
                calibrate.note_connection(a, tmp, "touch")
            said = json.loads((tmp / "connections.jsonl").read_text())
            self.assertEqual((said["torque"], said["reading"], said["source"], len(said["offsets"])), (False, "simulated", "mock", 7))
            a, bus, q0 = arm()                                      # and the first line of a log is on the disk before anything moves
            log = trial.ArmStream(tmp / "x.jsonl", trial.header(a, "none"), a)
            self.assertEqual(json.loads((tmp / "x.jsonl").read_text().splitlines()[0])["source"], "mock")
            log.f.close()

    def test_a_wrong_zero_of_any_joint_keeps_torque_off(self):
        with tempfile.TemporaryDirectory() as tmp:
            good, *_ = self.checked(tmp)
            first = json.loads((Path(tmp) / "profile-0.json").read_text())
        for k in range(7):
            for degrees in (-30., -10., 10., 30.):
                profile = fit.corrected(json.loads(json.dumps(first)), {})
                profile["joints"][k]["zeroOffsetTicks"] += round(degrees * 11.38)
                with self.subTest(joint=k, degrees=degrees), self.assertRaisesRegex(setup.Refused, "wrong zero"):
                    setup.guard_motion(self.real(profile=profile, joints=good))
        profile = fit.corrected(first, {})                          # and a servo whose own zero was moved since
        profile["joints"][2]["homingOffsetRef"] = 340
        with self.assertRaisesRegex(setup.Refused, "new zeros"):
            setup.guard_motion(self.real(profile=profile, joints=good))

    def test_poses_that_do_not_fit_together(self):
        """One pose read while the arm was not as the text said."""
        with tempfile.TemporaryDirectory() as tmp:
            good, *_ = self.checked(tmp)
        kin, m = trial.kinematics("stock"), CONFIG.profile["joints"]
        angles = lambda raw: [(x - j["zeroOffsetTicks"]) / (j["sign"] * j["ticksPerRadian"]) for x, j in zip(raw, m)]
        table = [(angles(raw), .080 if both else 0., both) for raw, both in good["poses"]["table"]]
        self.assertLess(fit.first_zeros(table, angles(good["poses"]["straight"]), kin)[1], 1.)
        table[1][0][1] += .15
        self.assertGreater(fit.first_zeros(table, angles(good["poses"]["straight"]), kin)[1], calibrate.MISS_MM)

    def test_the_calibration_from_the_first_question_to_the_last(self):
        """Joint check, touches broken off and taken up again, fit: an arm built up to 5 degrees off ends within its own intervals, with no file edited by hand."""
        with tempfile.TemporaryDirectory() as tmp, calibrate.mock_owner(dict(zero_mrad=90., play_mrad=6.), clock=link.Clock()) as (a, hands), contextlib.redirect_stdout(io.StringIO()):
            tmp, asked = Path(tmp), []
            hands.ask = lambda text: "45.3" if "in mm" in text else ""
            a.connect_only()
            calibrate.check_joints(a, tmp / "joints.json", hands, lambda s: None)
            first = json.loads((tmp / "profile-0.json").read_text())
            a.config, a.mapping = setup.check(dict(port="mock", base_fixed=True, profile=first)), calibrate.mapping_from_profile(first)
            self.assertEqual(calibrate.touches(a, tmp / "touches.jsonl", ask=lambda s: asked.append(s) or ("q" if len(asked) == 6 else hands(s)), tell=lambda s: None), 5)
            self.assertEqual(calibrate.touches(a, tmp / "touches.jsonl", ask=lambda s: asked.append(s) or hands(s), tell=lambda s: None), 18)
            self.assertEqual(len(asked), 6 + 13)
            f = fit.joint_check(tmp, fit.fit(tmp))
            done = fit.corrected(first, f["zero_ticks"])
            left = [abs((j["zeroOffsetTicks"] - 2048) * j["sign"] / .6519 - 1e3 * z) for j, z in zip(done["joints"], hands.bus.zero)]
        self.assertLess(max(left[1:5]), f["ranges"]["zero_mrad"][1])
        self.assertLess(left[5], f["ranges"]["roll_mrad"][1])
        self.assertLess(f["ranges"]["roll_mrad"][1], 45.)
        self.assertEqual([k for k in predict.jobs(f, done)[0]["assumed"] if k.startswith(("zero", "play", "roll"))], [])

    def test_the_words_of_the_joint_check_are_the_model_s(self):
        k = trial.kinematics("stock")
        q = player.home(k)                                      # reaches along -y: right is -x, up is +z
        p, R = k.fk(q)
        tip = lambda x: k.fk(x)[0] - p
        d = [tip(q + .1 * e) for e in np.eye(6)]
        self.assertTrue(d[0][0] < -.01 and d[1][2] > .01 and d[2][2] > .01 and d[3][2] < -.005 and d[4][0] < -.005, d)
        turned = k.fk(q + .1 * np.eye(6)[5])[1]
        self.assertGreater(float(np.cross(R[:, 1], turned[:, 1]) @ R[:, 0]), .09)       # about the way it points: clockwise from behind
        self.assertLess(k.jaw.to_open(1.), k.jaw.to_open(.5))
        k.fk([0., -.6, 1.2, 0., 0., 0.])                        # straight ahead, seen from behind: the finger that moves is on one side, the other stays on calibrate.STILL
        d = k.solver.data
        x = {b: np.mean([d.geom_xpos[g][0] for g in range(k.model.ngeom) if k.model.geom_bodyid[g] == k.model.body(b).id]) for b in ("Fixed_Jaw", "Moving_Jaw")}
        self.assertEqual("right" if x["Fixed_Jaw"] < x["Moving_Jaw"] else "left", calibrate.STILL)

    def test_the_real_arm_needs_the_owner(self):
        class Tty:
            isatty = staticmethod(lambda: True)

        class Pipe:
            isatty = staticmethod(lambda: False)
        with mock.patch.object(setup, "looks_like_serial_port", lambda p: True), self.assertRaisesRegex(setup.Refused, "agent"):
            setup.guard(self.real(), True, {"CLAUDECODE": "1"}, Tty)
        with mock.patch.object(setup, "looks_like_serial_port", lambda p: True), mock.patch.object(setup, "programs_above", lambda: [("node codex", set())]), \
                self.assertRaisesRegex(setup.Refused, "agent"):
            setup.guard(self.real(), True, {}, Tty)         # an emptied environment does not hide who started it
        with mock.patch.object(setup, "looks_like_serial_port", lambda p: True), mock.patch.object(setup, "programs_above", lambda: [("bash", {"HOME"}), ("gnome-terminal-server", set())]), \
                mock.patch.object(setup, "queue_at_work", list), mock.patch.object(setup, "agents_running", list):
            setup.guard(self.real(), True, {}, Tty)         # the only combination that passes
            for config, flag, env, stdin in ((self.real(), False, {}, Tty), (self.real(), True, {"SIMQ_HOME": "x"}, Tty), (self.real(), True, {"SIMQ_SMOKE": "1"}, Tty),
                                             (self.real(), True, {"CLAUDECODE": "1"}, Tty), (self.real(), True, {"CODEX_CI": "1"}, Tty), (self.real(), True, {"CURSOR_TRACE_ID": "1"}, Tty),
                                             (self.real(), True, {"CLAUDE_CODE_CHILD_SESSION": "1"}, Tty), (self.real(), True, {}, Pipe)):
                with self.assertRaises(setup.Refused):
                    setup.guard(config, flag, env, stdin)
        with self.assertRaises(setup.Refused):
            setup.guard(self.real(port="COM"), True, {}, Tty)

    def test_the_queue_must_rest_and_agents_are_named(self):
        """Nothing in the program can keep another one away from the arm's port, so the owner pauses the queue and closes the agents, and the guard looks."""
        class Tty:
            isatty = staticmethod(lambda: True)
        with mock.patch.object(setup, "looks_like_serial_port", lambda p: True), mock.patch.object(setup, "programs_above", list), mock.patch.object(setup, "agents_running", list), \
                tempfile.TemporaryDirectory() as tmp, mock.patch("simq.store.HOME", Path(tmp)):
            setup.guard(self.real(), True, {}, Tty)             # no queue was ever here
            (Path(tmp) / "queue.sqlite").touch()
            from simq import store
            with contextlib.closing(store.connect()), open(Path(tmp) / "run.lock", "w") as f:
                fcntl.flock(f, fcntl.LOCK_EX)                   # as python -m simq run holds it
                with self.assertRaisesRegex(setup.Refused, "the simulation queue is not at rest .it is not paused.. Type python -m simq pause"):
                    setup.guard(self.real(), True, {}, Tty)
                (Path(tmp) / "paused").touch()
                setup.guard(self.real(), True, {}, Tty)
            setup.guard(setup.mock_config(), False, {"SIMQ_HOME": "x"}, None)       # the mock arm asks nothing of the kind
        with mock.patch.object(setup, "looks_like_serial_port", lambda p: True), mock.patch.object(setup, "programs_above", list), mock.patch.object(setup, "queue_at_work", list), \
                mock.patch.object(setup, "agents_running", lambda: ["claude (4711)"]), mock.patch.object(setup, "warned", []), contextlib.redirect_stdout(io.StringIO()) as said:
            for _ in range(3):
                setup.guard(self.real(), True, {}, Tty)
        self.assertEqual(said.getvalue().count("claude (4711)"), 1)
        with subprocess.Popen(["bash", "-c", "exec -a claude sleep 20"]) as p:
            time.sleep(.3)
            self.assertIn(f"claude ({p.pid})", setup.agents_running())
            p.kill()

    def test_what_an_agent_left_behind_is_named(self):
        """A program that a closed session started goes on without it, and only its environment still says whose it was. The queue at rest is no such program, its jobs are."""
        clean = {k: v for k, v in os.environ.items() if not setup.marked([k])}
        by_an_agent = dict(clean, CLAUDECODE="1")
        named = lambda p: [x for x in setup.agents_running() if f"({p})" in x]
        with subprocess.Popen(["sleep", "20"], env=by_an_agent) as left, subprocess.Popen(["sleep", "20"], env=clean) as own:
            time.sleep(.3)
            self.assertEqual((named(left.pid), named(own.pid)), ([f"sleep ({left.pid}), started by an agent"], []))
            left.kill(), own.kill()
        with tempfile.TemporaryDirectory() as tmp, mock.patch("simq.store.HOME", Path(tmp)):
            host = Path(tmp) / "src" / "simq" / "child.py"
            host.parent.mkdir(parents=True)
            host.write_text("import subprocess, sys\nprint(subprocess.Popen(['sleep', '20']).pid, flush=True)\nsys.stdin.read()\n")
            first = "import subprocess, sys\nsubprocess.run([sys.executable, sys.argv[3]])"
            with subprocess.Popen([sys.executable, "-c", first, "simq", "run", str(host)], env=by_an_agent, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as queue:
                job = int(queue.stdout.readline())
                worker = int(Path(f"/proc/{job}/stat").read_text().rsplit(")", 1)[1].split()[1])
                self.assertTrue(all(map(named, (queue.pid, worker, job))))          # nobody holds the queue's lock: no queue, but three leftovers
                (Path(tmp) / "run.pid").write_text(str(queue.pid))
                with open(Path(tmp) / "run.lock", "w") as f:
                    fcntl.flock(f, fcntl.LOCK_EX)
                    self.assertEqual([bool(named(p)) for p in (queue.pid, worker, job)], [False, False, True])
                os.kill(job, 9)
                queue.stdin.close()
        self.assertEqual(setup.few([str(i) for i in range(10)], 8), "0; 1; 2; 3; 4; 5; 6; 7 and 2 more")

    def test_a_real_robot_cannot_even_be_built_here(self):
        with self.assertRaises(setup.Refused):
            robot.ArmRobot(self.real(), None, None, owner=False)
        with mock.patch.dict(os.environ, SIMQ_HOME="x"), self.assertRaises(setup.Refused):
            robot.ArmRobot(self.real(), None, None, owner=True)
        for protocol in (n for n in drivers.available() if n != "mock"):    # nor the bridge's own driver, however it is started
            with self.assertRaises(PermissionError), mock.patch.object(setup, "owner_config", self.real):
                drivers.create(protocol)
        self.assertGreater(len(drivers.available()), 1)
        drivers.create("mock")

    def test_stop_key_runs_in_its_own_thread(self):
        master, slave = os.openpty()
        hit = []
        with stopkey.StopKey(slave, lambda: hit.append(time.monotonic())) as k:
            t = time.monotonic()
            os.write(master, b"x")
            time.sleep(.15)                                 # the loop is busy
            self.assertTrue(hit and hit[0] - t < .1 and k.pressed)
        os.close(master), os.close(slave)
        with open(os.devnull) as f, self.assertRaises(RuntimeError):
            stopkey.StopKey(f.fileno()).__enter__()

    def test_the_owner_page(self):
        page = checklist.checklist()
        at = [page.index(x) for x in ("FALLS", "Have ready", "1. Read the labels, then fix the base", "read the labels of all seven servos and of the supply", "Stand the base flat", "Sheet K5", "Sheet K3", "3. Get the laptop ready", "arm.run rehearse", "4. Before the USB cable goes in", "simq pause", "Close every agent session", "arm.run alone", "simq resume", "5. Wake the arm up", "USB cable in, power supply still off", "arm.run setup", "Only then switch the power on", "arm.run bridge", "arm.calibrate joints private/cal1",
                                      "6. Touch the crosses", "arm.calibrate touch", "arm.fit private/cal1", "7. Film every motion", "8. Slow motion", "arm.calibrate excite", "THERE", "trembling by up to 3 degrees", "within 6 seconds, the arm drops. Did nobody hold it? No second start until the lead engineer has read the log: power off, show it to the agent", "weighs itself", "If the hand goes on turning about its own length, press any key",
                                      "9. The forecast that every try needs", "Arm power off, USB cable out", "10. First pick", "--object block --owner", "20 tries. Each Enter", "arm.run score", "11. The other two",
                                      "only if the block landed within 15 points", "Plate, 20 tries", "Spoon, 20 tries, whatever the others did", "camera depth")]
        self.assertEqual(at, sorted(at))
        for gone in ("48 mm", "izard", "taped finger", "arm.json", "Export"):            # what the owner needs no more
            self.assertNotIn(gone, page)
        for there in (f"<code>cd {checklist.WORK}/integration &amp;&amp; source scripts/env.sh</code>", f"to {checklist.WORK}/films/real, each named by its id", "0.5 kg", "robot-sim", "in its rack (K3)", f"Now keep {setup.FREE_PLATE_MM} mm free all round and up, YOUR PLACE too"):
            self.assertIn(there, page)
        for there in ("two flat strips of wood, 100 mm long, 70 mm high and 8 mm thick", "3 mm beyond the line through the cross", "at 3 mm the program refuses every place"):
            self.assertIn(there, checklist.sheets())
        self.assertEqual(len(checklist.blanks()["depth"]), 15)
        box = page[page.index('class="stop"'):page.index("Have ready")]
        for there in ("STAY AWAY means that it is folded back over its base, or that nobody knows for certain where it is. Do not go to it. From YOUR PLACE press any key: it falls, perhaps BACKWARDS",
                      "Look first, from YOUR PLACE: go to it only if the hand is in front of the base. If the arm is folded back or jumped, stay away and press any key", f"swing the fingertip by up to {checklist.runs_away()} in simulation, but not past those {setup.FREE_MM} mm", f"up to {checklist.drops()} mm behind the turning axis", "take hold of it, from its RIGHT side only", "can move while it only holds its pose", f"everybody, you too, stays {setup.FREE_MM} mm away", "NOBODY IS EVER BEHIND THE BASE", "folds back over its own base", "BACKWARDS", "arm power off AND its USB cable out",
                      "within half a minute", f"Both times, after {run.WAITS_S:.0f} seconds or sooner, it lets go by itself", "If that is &quot;Do not run it again&quot;: power off, USB out, and only then show the agent the sentence", "feel the joint that it names: it must resist turning like its neighbours, its horn screw tight. Then step 5 must pass again",
                      "No start before that, not even if <code>python -m arm.run why</code> answers YES"):
            self.assertIn(there, box)
        self.assertIn("THE ARM HOLDS STILL AND WAITS FOR YOU", box)
        a, _, q0 = ready(tell=(said := []).append)
        with self.assertRaises(api.Stopped):
            a.wait_for_hand("same", "a test")
        self.assertIn("THE ARM HOLDS STILL AND WAITS FOR YOU", said[0])     # word for word what the screen says
        self.assertEqual(set(re.findall(r"\b[A-Z]{4,}\b", page)) & {"RUNS", "NEEDLESS", "DROPS", "LETSGO", "LETGO", "CYCLE", "FORECAST"}, set())
        self.assertRegex(box, r"stop a healthy arm too, in simulation in \d+ of \d+ tries<")
        self.assertRegex(page, r"outside 36 to 66 ms per round the arm gets no torque")
        self.assertIn("read cal2 wherever this page says cal1", page)
        self.assertIn("Change nothing in a servo", page)
        order = [page.index(x) for x in ("Close every agent session", "restart the laptop", "type the first line of step 3", "arm.run alone")]
        self.assertEqual(order, sorted(order))
        self.assertLess(page.index("Close the browser and all other programs: a hitch of half a second cuts the torque"), page.index("arm.calibrate excite"))
        self.assertIn("another program controls the arm, wait ten seconds and type it again", page)
        self.assertIn("another program controls", bridge_server.BUSY_ERROR)         # the words by which the program knows it
        self.assertIn("20 minutes to an hour", page)
        self.assertLess(len(" ".join(re.sub(r"<style>.*?</style>|<[^>]+>", " ", page, flags=re.S).split())), 12583)         # printed from Firefox on 27 December 2026: with 12582 it is two letter sheets, with 12593 three. One line more in the red box moved a whole step to the second sheet and its foot to a third: print it again after every change
        eight = page[page.index("8. Slow motion"):page.index("9. The forecast")]
        self.assertIn("Only after steps 1 to 7, with the joint check of step 5 passed", eight)
        one = page[page.index("1. Read the labels"):page.index("2. Grip and sizes")]
        for there in ("Before its power supply is switched on for the first time", "Servos 1 to 3, the large ones: 3095, and 12 V or C002", "Servos 4 to 7, the small ones: 3215, and 12 V, C018 or C047", "beside OUTPUT: 12 V DC, 4 A or more",
                      "The same servos exist for 7.4 V (C001, C044, C046), look alike, and 12 V may destroy them", "If a label says something else or cannot be read, the supply stays off: show an agent a photo"):
            self.assertIn(there, one)
        for label, kind in zip(setup.LABELS, (("3095", "12 V or C002"), ("3215", "12 V, C018 or C047"), ("12 V DC, 4 A or more",))):       # the page and the screen ask for the same words
            self.assertTrue(all(k in label and k in one for k in kind), label)
        known = json.loads((HERE / "sources.json").read_text())["labels"]
        self.assertGreater(len(json.dumps(known)), 1000)
        order = [eight.index(x) for x in ("Before you take the arm, look from YOUR PLACE: is anybody or anything behind the base?", "Never lean over the arm or walk round it to look", "s cable not wound round the wrist", "torque comes on", "Let go at once, step back", f"a part that fails can swing the hand by up to {checklist.runs_away()}", "To YOUR PLACE, one hand at the power switch",
                                          "Only from there: Enter starts the motion, once the screen says so", f"If a joint does not follow within {run.LET_GO_S:.0f} seconds, the arm drops", "Did nobody hold it? No second start until the lead engineer has read the log", "twice the usual friction may not get through this, and can drop backwards", "If the hand goes on turning about its own length, press any key", "Take hold of it only if the screen asks for your hand, from its RIGHT side only, by the forearm as before", "When it says STAY AWAY, stay away")]
        self.assertEqual(order, sorted(order))
        self.assertLess(eight.index("take it by the forearm, fingers out of the joints and the jaw"), eight.index("torque comes on"))      # where the hand belongs stands where it takes the arm for the first time
        self.assertIn("After any stop but your own key, do what the last line on the screen says", box)
        self.assertNotIn("Tell the agent if it happens more often", page)
        self.assertNotRegex(eight[eight.index("torque comes on"):], r"(?i)look")     # nobody leans over an arm with torque to see what is behind it
        self.assertNotIn("from the side", page)
        self.assertNotIn("pip install", page)

    def test_the_free_zone_holds_what_the_model_found(self):
        """arm/results/room.json: whatever the simulated arm reached behind its base, folded back, falling or running away there, with an object or without, stays inside what the page keeps free, and 50 mm are left."""
        z, free, high = checklist.room(), setup.FREE_MM, setup.FREE_UP_MM
        self.assertEqual((z["code"], z["edge_mm"]), ([trial.plays_hash()], checklist.EDGE_MM))
        self.assertEqual(z["jobs"][0], z["jobs"][1])
        there = [z["fold"], *z["fold"]["with_object"].values(), *(x["worst"] for x in z["falls"].values()), *(x[k] for x in z["away"].values() for k in ("with_torque", "falling"))]
        self.assertGreater(len(there), 12)
        self.assertLessEqual(max([z["reach_mm"]] + [x["straight"] for x in there]), free - 50)
        self.assertLessEqual(max([z["high_mm"]] + [x["above"] for x in there]), high - 50)
        self.assertGreater(z["horns"]["passed"], 50)
        self.assertLess(z["horns"]["start_differs_mrad"], 1.)       # wherever the horns sit, the arm starts and folds the same way
        self.assertLessEqual(max(checklist.drops(), checklist.falls_back()[0]), free - 50)
        page = checklist.checklist()
        for there in (f"{free} mm on any side, BEHIND it too, and {high} mm up", f"in simulation up to {checklist.drops()} mm behind the turning axis", f">{free}</text>", f">{checklist.EDGE_MM}</text>", "YOUR PLACE"):
            self.assertIn(there, page)
        self.assertIn(f"{free} mm of its turning axis on any side, BEHIND it too", setup.ASK["base_fixed"])

    def test_a_plate_in_the_jaw_needs_more_room(self):
        """Stretched out with a plate the arm reaches past the circle that is enough for everything else: the page and the screen say so."""
        self.assertGreater(setup.FREE_PLATE_MM, 852)                # the highest point of a plate of 180 mm, see arm/setup.py
        for kind, near in (("block", setup.FREE_MM), ("spoon", setup.FREE_MM), ("plate", setup.FREE_PLATE_MM), (None, setup.FREE_MM)):
            out = io.StringIO()
            with mock.patch.multiple(run, filmed=mock.DEFAULT, trial_log=mock.DEFAULT, Held=mock.DEFAULT, StopKey=mock.Mock(side_effect=KeyError)), contextlib.redirect_stdout(out), self.assertRaises(KeyError):
                run.watched(SimpleNamespace(state="connected", tell=print, key=None), None, None, ".", "x", **({"test": dict(object=kind)} if kind else {}))
            self.assertIn(f"BEHIND the base, within {near} mm of the turning axis", out.getvalue())

    def test_the_screen_sends_nobody_to_an_arm_that_is_not_in_front(self):
        """arm/results/words.json: 24 faults and pairs of faults at up to 11 moments of a try, on new simulated arms. Every time the screen asked for a hand, all of the arm's hand was in front of the turning axis.
        Nobody was asked for in the first two seconds after the torque, when the encoders have not proved themselves yet."""
        z = checklist.said()
        self.assertEqual(z["code"], [trial.plays_hash()])
        come, away = z["orders"]["come"], z["orders"]["away"]
        self.assertGreater(min(come["runs"], away["hand_really_behind"]), 200)      # else it shows nothing
        self.assertEqual((come["hand_really_behind"], come["called_back"]), (0, 0))
        self.assertLess(come["hand_behind_mm"], -45)                # in front of the base too
        self.assertEqual({k for k, x in z["by_rule"].items() if "come" in x}, set(run.HAND))
        self.assertLessEqual(max(come["straight_mm"], away["straight_mm"]), setup.FREE_MM - 50)
        for k, x in z["by_fault"].items():
            self.assertEqual(sum(w["come"] for w in x.values()) > 0, k in ("thermometer dead", "loads dead", "loads stuck"), k)
            if k.startswith("encoder") and k.endswith("freezes"):       # never found out: only if the owner's key ended the last hold in the next second
                self.assertEqual({when for when, w in x.items() if w["unnoticed"]} - {"end"}, set(), k)
        self.assertEqual(z["lost"], [])
        self.assertEqual(set(z["first_2_s"]), {"one encoder", "a whole servo", *room.PAIRS})
        for k, x in z["first_2_s"].items():
            self.assertGreaterEqual(x["cut"] + x["away"], 140, k)
            self.assertEqual(x["come"], 0, k)

    def test_a_healthy_arm_is_hardly_ever_asked_for_more(self):
        """arm/results/starts.json: a made-up hand lifts healthy simulated arms from their rest to the start pose. If it does what the screen asks at first, every joint has moved on the way in at least 9 of 10 starts."""
        z = json.loads((trial.HERE / "results" / "starts.json").read_text())
        self.assertEqual((z["code"], z["moved_mrad"], z["simulated"]), ([trial.plays_hash()], 1e3 * run.MOVED, True))
        self.assertEqual(len(z["ways"]), 8)
        for x in z["ways"]:
            self.assertGreaterEqual(x["starts"], 40)
            self.assertEqual(x["there"], x["starts"], x["held"])            # it came to THERE every time
            if x["held"] != "by the forearm, straight up":                  # there nothing turns the hand on the way: the screen has to ask
                self.assertLessEqual(x["asked_for_more"], .1 * x["starts"], x["held"])

    def test_no_healthy_arm_waits_longer_for_its_enter(self):
        """arm/results/firm.json. Enter counts only once every encoder has followed the trembling. On healthy simulated arms at 8 to 55 ms per reading that is long before LET_GO_S is over; a made-up hand that holds on for
        1 to 12 s never kept a joint from it; and an encoder that froze as the torque came on never got as far as the motion."""
        z = json.loads((trial.HERE / "results" / "firm.json").read_text())
        self.assertEqual((z["code"], z["simulated"], z["jobs"][0]), ([trial.plays_hash()], True, z["jobs"][1]))
        self.assertEqual(set(z["paces"]), {"8 ms", "18 ms", "36 ms", "55 ms"})
        for k, x in z["paces"].items():
            self.assertGreaterEqual(x["runs"], 32)
            self.assertEqual(x["stopped_by"], {}, k)
            self.assertLess(x["proved_s"][2], run.WARN_S, k)
            self.assertLess(x["enter_counts_s"][2], run.LET_GO_S + .06, k)       # one reading at most
        held = [x for k, x in z["start"].items() if k.endswith(" N")]
        self.assertGreater(sum(x["runs"] for x in held), 90)
        self.assertEqual(sum(x["encoders_not_proved"] for x in held), 0)
        for k, x in z["late"].items():
            self.assertGreaterEqual(x["runs"], 16)
            self.assertEqual((x["motion_began"], x["asked_for_a_hand"]), (0, 0), k)
            self.assertLess(x["hand_behind_mm"], -45, k)
            self.assertLess(x["fingertip_ran_mm"], 250, k)      # 226 for the elbow in pkg4-firm03. It was 118 with the older servo model and 5 s to wait: a servo whose own encoder stands still pushes on until the torque goes

    def test_how_often_a_healthy_arm_is_stopped(self):
        """arm/results/good.json: whole tries of healthy simulated arms, whose stops the page counts. The same arms with the servo model from before 25 December stand beside them: what is worse now comes from the servos, not from
        the program."""
        z = json.loads((trial.HERE / "results" / "good.json").read_text())
        self.assertEqual((z["code"], z["simulated"], z["jobs"][0], set(z["good"])), ([trial.plays_hash()], True, z["jobs"][1], {"ordinary", "older servos"}))
        stops = {}
        for name, x in z["good"].items():
            self.assertEqual({o: y["tries"] for o, y in x.items()}, {"block": 30, "spoon": 30, "plate": 30}, name)
            stops[name] = sum(y["needless"] + y["hit"] for y in x.values())
            self.assertLessEqual(sum(y["needless"] for y in x.values()), 3, name)      # 2 before the rule of Limits.numb. It is not the cause: the same 180 tries on 60 other arms ended needlessly 8 times with it and 8 times without
            self.assertLess(max(y["stands_s"] for y in x.values()), .85 * robot.Limits.numb[1], name)      # how long the reading of a healthy joint stood still at the most
        self.assertLessEqual(stops["ordinary"], 9)
        self.assertLessEqual(stops["older servos"], 2)
        self.assertIn(f"in {stops['ordinary']} of 90 tries", checklist.needless())

    def test_what_the_agent_is_told_after_a_stop(self):
        """arm/results/firm.json: stops with one known cause on simulated arms that were not used to write arm/why.py. The true cause is nearly always among those that it says fit, and another start is never
        advised: behind each of these stops a slipped horn or stripped gears can hide."""
        z = json.loads((trial.HERE / "results" / "firm.json").read_text())["known"]
        self.assertEqual(set(z), set(firm.KNOWN))
        stopped = lambda x: sum(x["stopped_by"].values())
        self.assertGreater(sum(map(stopped, z.values())), 150)
        for name, x in z.items():
            self.assertGreaterEqual(x["at_least_possible"], .9 * stopped(x), name)
            self.assertEqual(x["another_start"], 0, name)

    def test_nobody_comes(self):
        """An arm in doubt beeps and counts down, and lets go by itself in time. With one thermometer dead and that servo warming by 1 degree per second, an imposed rate, it is at 60 degrees when the page wants a hand there."""
        a, bus, q0 = ready(tell=(said := []).append)
        a.comes, k, advance, heat = run.WAITS_S, bus.map[3][0], bus.advance, []

        def warmer():
            n = bus.n
            advance()
            bus.heat[k] += simbus.DT * (bus.n - n)
            if a.held_at is not None:
                heat.append((a.clock() - a.held_at, bus.heat[k]))
        bus.advance = warmer
        with tempfile.TemporaryDirectory() as tmp:
            log = run.trial_log(a, Path(tmp) / "x.jsonl", "test")
            for _ in range(40):
                a.step(command(a, q0))
            bus.cold = {3}
            with self.assertRaises(api.Stopped) as s:
                for _ in range(40):
                    a.step(command(a, q0))
            log.end(a.reading.t)
        self.assertTrue(s.exception.torque_cut)
        self.assertFalse(bus.on)
        self.assertTrue(run.WAITS_S <= a.stopped_at - a.held_at < run.WAITS_S + .1)
        self.assertIn("THE ARM HOLDS STILL", said[0])
        self.assertIn(f"It waits for {run.WAITS_S:.0f} seconds", said[1])
        self.assertEqual([int(re.search(r"(\d+) seconds left", x)[1]) for x in said[2:]], [40, 30, 20, 10])
        self.assertTrue(all(x.startswith("\a") for x in said[2:]))
        self.assertTrue(all("STAY AWAY and press any key" in x for x in said[2:]))         # nobody here can show where the arm is
        at = lambda t: float(np.interp(t, *np.array(heat).T))
        self.assertTrue(58. < at(30.) < 62., at(30.))
        self.assertTrue(72. < at(run.WAITS_S) < 76., at(run.WAITS_S))

    def test_every_program_ends_with_the_next_command(self):
        """The folder in it is the one that was used, so nobody types into the wrong one after a second joint check."""
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp) / "cal7"
            for words, answers, then in ((["arm.calibrate", "joints", str(folder), "--mock"], "\n" * 16 + "45,3\n" + "\n" * 5, "arm.calibrate touch {} --mock"), (["arm.calibrate", "touch", str(folder), "--mock"], "\n" * 18, "arm.fit {}"),
                                         (["arm.fit", str(folder)], "", "arm.calibrate excite {} --mock")):
                r = subprocess.run([sys.executable, "-m", *words], input=answers, capture_output=True, text=True, cwd=trial.HERE.parent, timeout=180)
                self.assertIn(f"\n  python -m {then.format(folder)}\n", r.stdout, r.stderr[-800:])
            (folder / "not-started").mkdir()                        # the slow motion stopped because a reading was in doubt: nobody is sent to it again
            (folder / "not-started" / "cal7-excite-00-120000.jsonl").write_text("".join(json.dumps(x) + "\n" for x in (
                dict(format=record.STREAM, kind="header", source="mock", started_at=run.now()), dict(kind="end", t=1., outcome=None, stop="bad_reading", began=False, again=False, sentence="bad_reading: servos [3] say they are colder"))))
            r = subprocess.run([sys.executable, "-m", "arm.fit", str(folder)], capture_output=True, text=True, cwd=trial.HERE.parent, timeout=180)
            self.assertEqual(r.stdout.strip().splitlines()[-2:], ["The touches are done, but the last slow motion was stopped by bad_reading: servos [3] say they are colder.", run.SHOW], r.stderr[-800:])
            self.assertNotIn("arm.calibrate excite", r.stdout)
            self.assertEqual(json.loads((folder / "fit.json").read_text())["stopped"], "bad_reading: servos [3] say they are colder")
            measured = dict(source="real", measured=dict(touch={}, servo={}))
            self.assertEqual(fit.last_words(folder, measured), "Done. Tell the agent, once the arm's power is off and its USB cable out: cal7 is done.")
            doubt = fit.last_words(folder, dict(measured, stopped="bad_reading: servos [3] say they are colder"))        # it came at the end of a finished motion, while the arm waited for the hand
            self.assertRegex(doubt, r"^cal7 is measured, but the last slow motion ended in doubt: bad_reading: servos \[3\] say they are colder\.\nDo not run it again\. Switch the arm's power off, pull its USB cable")
            told = subprocess.run([sys.executable, "-m", "arm.checklist", "--help"], capture_output=True, text=True, cwd=tmp, env=dict(os.environ, PYTHONPATH=str(trial.HERE.parent)), timeout=120)
            self.assertIn("usage:", told.stdout)
            self.assertFalse((Path(tmp) / "--help").exists())
        self.assertEqual(calibrate.after("arm.calibrate touch", argparse.Namespace(folder=Path("private/cal2"), mock=False)), "python -m arm.calibrate touch private/cal2 --owner-at-the-switch")

    def test_score_without_its_file(self):
        """A mistyped name, none at all, or some other file: a sentence that says what to type"""
        with tempfile.TemporaryDirectory() as tmp:
            other = Path(tmp) / "other.json"
            other.write_text('{"kind": "touch"}\n{"kind": "touch"}\n')
            for words, said in ((["--prediction", "arm/predictions/ID.json"], "There is no file arm/predictions/ID.json. Type --prediction arm/predictions/"), ([], "Which forecast"), (["--prediction", tmp], "There is no file"),
                                (["--prediction", str(other)], "is no forecast")):
                with mock.patch("sys.argv", ["", "score", *words]), self.assertRaises(setup.Refused) as e:
                    run.main()
                self.assertTrue(str(e.exception).startswith(said) or said in str(e.exception), e.exception)
                self.assertIn("with the file name that the agent gave you", str(e.exception))

    def test_the_plate_waits_for_the_block(self):
        """On the real arm no plate before the block came within 15 points of its forecast. The spoon has no say."""
        p = dict(status="calibrated", objects={o: dict(tests=[{}] * 20, expected_rate=e, twenty_tries_90=[15, 20]) for o, e in (("block", .95), ("spoon", .9), ("plate", .9))})
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp) / "p1.json").write_text(json.dumps(p))
            path, tell = Path(tmp) / "tries.jsonl", lambda: run.plate_waits(Path(tmp) / "p1.json", tmp, p)
            add = lambda kind, worked, n=20: [record.append(path, dict(request=dict(set="p1", task=kind, index=i), source="real", delivered=i < worked, trial=f"p1-{kind}-{i:02d}", hashes=dict(prediction="x"))) for i in range(n)]
            add("spoon", 18)
            with self.assertRaisesRegex(setup.Refused, "the block has not had all its tries"):
                tell()
            add("block", 15, 19)
            with self.assertRaisesRegex(setup.Refused, "the block has not had all its tries"):
                tell()
            add("block", 0, 1)
            with self.assertRaisesRegex(setup.Refused, "the block worked in 15 of 20 tries and 95% was expected"):
                tell()
            path.write_text("")
            add("block", 17), add("spoon", 2)
            tell()

    def test_before_the_cable_goes_in(self):
        with mock.patch.object(setup, "agents_running", lambda: ["claude (4711)"]), mock.patch.object(setup, "queue_at_work", lambda: ["2 of its jobs still run"]), contextlib.redirect_stdout(io.StringIO()) as said:
            self.assertFalse(run.alone())
        self.assertIn("simq pause", said.getvalue())
        self.assertIn("claude (4711)", said.getvalue())
        self.assertIn("restart the laptop", said.getvalue())
        with mock.patch.object(setup, "agents_running", list), mock.patch.object(setup, "queue_at_work", list), contextlib.redirect_stdout(io.StringIO()) as said:
            self.assertTrue(run.alone())
        self.assertIn("may go in", said.getvalue())

    def test_the_first_connection_notes_the_cycle(self):
        with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()) as said:
            a, bus, _ = arm(dict(read_ms=50.))
            a.connect_only()
            calibrate.note_connection(a, tmp, "joints")
            row, = record.lines(Path(tmp) / "connections.jsonl")
        self.assertFalse(bus.on)
        self.assertEqual((row["torque"], row["cycle"]), (False, dict(read_ms=50., longest_read_ms=50., cycle_ms=54., readings=20)))
        self.assertIn("takes 50 ms, so a round of the program lasts 54 ms (36 to 66", said.getvalue())

    def test_every_command_on_the_page_exists(self):
        """The program it names knows its verb and its options."""
        commands = {" ".join(x.split()) for x in re.findall("`(python -m .+?)`", str(checklist.STEPS))}
        self.assertGreater(len(commands), 9)
        for module in sorted({c.split()[2] for c in commands}):
            told = subprocess.run([sys.executable, "-m", module, "--help"], capture_output=True, text=True, cwd=trial.HERE.parent, timeout=120)
            told = told.stdout + told.stderr
            for c in (c.split()[3:] for c in commands if c.split()[2] == module):
                for word in [c[0]] * (module != "arm.fit") + [x for x in c if x.startswith("--")]:
                    self.assertIn(word, told, (module, c))

    def test_what_the_agent_is_told_after_a_calibration_works(self):
        """arm.fit writes the agent's commands into fit.json. Every program in them knows its verb and options, and no job is ended after the usual 15 minutes."""
        told = fit.for_the_agent(Path("private/cal2"))
        for words, module in (("simq submit", ["simq", "submit"]), ("simq wait", ["simq", "wait"]), ("arm.predict jobs", ["arm.predict", "--help"]), ("arm.predict freeze", ["arm.predict", "--help"])):
            line, = [x for x in told if words in x]
            r = subprocess.run([sys.executable, "-m", *module] + ["--help"] * (module[-1] != "--help"), capture_output=True, text=True, cwd=trial.HERE.parent, timeout=120)
            for option in re.findall(r"(?<= )--[a-z]+", line) + [words.split()[1]]:
                self.assertIn(option, r.stdout + r.stderr, line)
        submit, = [x for x in told if "simq submit" in x]
        self.assertIn("--entry arm.predict:job --jobs private/cal2/jobs.jsonl", submit)
        self.assertIn("--timeout 7200", submit)
        self.assertTrue(callable(predict.job))
        self.assertEqual(len(list(predict.jobs())), 3)
        self.assertIn("all three are done", " ".join(told))

    def test_measured_sizes(self):
        """What sheet K3 asks for, on a plate and a block of the player's own sizes, gives those sizes back."""
        blank = checklist.blanks()
        self.assertEqual(predict.measured_sizes(blank), {})
        d, h, foot, wall = (1e3 * x for x in player.SIZES["plate"])
        a, b, c = (1e3 * x for x in player.SIZES["block"])
        blank["sizes_mm"].update(plate_diameter=d, plate_height=h + wall, plate_base=foot, plate_rim=[wall, wall], block_long=a, block_short=b, block_height=c, home_plate_diameter=270.)
        got = predict.measured_sizes(blank)
        self.assertEqual(set(got), {"block", "plate"})
        for k, size in got.items():
            np.testing.assert_allclose(size, player.SIZES[k], atol=1e-9)

    def test_the_words_for_placing_match_the_scene(self):
        """The plate's rim is nearer the arm than its foot, so the side one eats from faces the arm; the spoon's bowl is further away than its handle;
        the rack stands where the page says. The arm's axis is at 0, and what is further off has the smaller y."""
        def at(test):
            m = mujoco.MjModel.from_xml_string(simbus.scene_xml("stock", trial.scene(test, {}, 1, trial.nominal_sheet())[0]))
            d = mujoco.MjData(m)
            mujoco.mj_forward(m, d)
            return {m.geom(g).name: d.geom_xpos[g] for g in range(m.ngeom)}, trial.place(test, trial.nominal_sheet())["pick"][1]
        plate, line = at(dict(object="plate", pick="P5", goal="P5", turn=0))
        self.assertGreater(plate["o1"][1], plate["o0"][1] + .005)
        self.assertIn("one eats from towards the arm", run.placing(dict(object="plate", pick="P5", goal="P5", turn=0)))
        faces = plate["rack1"][1] + .004 - line, plate["rack0"][1] - .004 - line
        self.assertAlmostEqual(faces[0], -.003, delta=.0005)
        self.assertAlmostEqual(faces[1] - faces[0], player.SIZES["plate"][1] + player.SIZES["plate"][3] + .0015, delta=1e-6)
        spoon, line = at(dict(object="spoon", pick="P5", goal="P8", turn=90))
        self.assertLess(spoon["o1"][1], spoon["o0"][1] - .05)
        self.assertAlmostEqual(spoon["o0"][1], line, delta=1e-6)
        self.assertIn("bowl away from the arm", run.placing(dict(object="spoon", pick="P5", goal="P8", turn=90)))

    def test_the_sheet_of_crosses_has_true_size(self):
        """Its bar, and the crosses' distances, read back from the PDF's own drawing commands."""
        import re
        import zlib
        with tempfile.TemporaryDirectory() as tmp:
            for paper, (w, h) in checklist.PAPER.items():
                checklist.crosses(Path(tmp) / "x.pdf", paper)
                raw = (Path(tmp) / "x.pdf").read_bytes()
                box = [float(x) for x in re.search(rb"/MediaBox \[(.+?)\]", raw).group(1).split()]
                np.testing.assert_allclose(np.array(box[2:]) * 25.4 / 72., (w, h), atol=.01)
                drawn = b""
                for part in re.findall(rb"stream\r?\n(.*?)\r?\nendstream", raw, re.S):
                    try:
                        drawn += zlib.decompress(part) + b"\n"
                    except zlib.error:
                        pass
                lines = np.array([[float(x) for x in m] for m in re.findall(rb"([\d.]+) ([\d.]+) m\n([\d.]+) ([\d.]+) l\n", drawn)]) * 25.4 / 72.
                up = lines[(abs(lines[:, 0] - lines[:, 2]) < 1e-3) & (abs(abs(lines[:, 1] - lines[:, 3]) - 12.) < .01)]        # the crosses' own upright strokes
                self.assertEqual(len(up), 9)
                np.testing.assert_allclose(np.unique(up[:, 0].round(2)), w / 2 + np.array([-80., 0., 80.]), atol=.02)
                np.testing.assert_allclose(np.unique(((up[:, 1] + up[:, 3]) / 2).round(2)), h / 2 + 2. + np.array([-85., 0., 85.]), atol=.02)


class Feel(unittest.TestCase):
    def test_only_where_the_search_can_reach_the_table(self):
        k, spec = trial.kinematics("stock"), robot.spec_for(CONFIG)
        phases = lambda test: [s.phase for s in player.plan(trial.place(test, trial.nominal_sheet()), spec, k, feel=True)]
        self.assertNotIn("+feel table", phases(TEST))               # the hand holds a block 14 mm up
        self.assertIn("+feel table", phases(dict(object="spoon", pick="P5", goal="P8", turn=90)))

    def test_the_spoon_is_found_on_a_table_3_mm_too_high(self):
        test = dict(object="spoon", pick="P5", goal="P8", turn=90)
        r = trial.run(test, CONFIG, dict(low_mm=3.), 1, options=dict(feel=True))
        self.assertTrue(r["delivered"], r["metrics"])
        self.assertAlmostEqual(r["metrics"]["felt_mm"], 3., delta=.6)
        self.assertTrue(0. < r["metrics"]["touch_N"] <= trial.TOUCH_N)
        self.assertFalse(trial.run(test, CONFIG, dict(low_mm=3.), 1)["delivered"])


class Again(unittest.TestCase):
    """A film shows the scored try only if that try can be repeated to the last digit."""
    def test_a_log_is_found_from_the_folder_that_holds_the_worktrees(self):
        """arm/results/clip6.json names its logs that way, and an exported copy of the queue lies two folders deeper than a worktree."""
        for clip in json.loads((HERE / "results" / "clip6.json").read_text())["clips"].values():
            self.assertRegex(clip["log"], "^simq/runs/")
        with tempfile.TemporaryDirectory() as tmp:
            log = Path(tmp).resolve() / "simq/runs/a/x.jsonl"
            log.parent.mkdir(parents=True)
            log.write_text("")
            for place in ("film/arm/replay.py", f"simq/src/{40 * '0'}/arm/replay.py"):
                with mock.patch.object(replay, "__file__", str(Path(tmp) / place)):
                    self.assertEqual([replay.logged(x) for x in ("simq/runs/a/x.jsonl", str(log), "simq/runs/gone.jsonl")], [str(log), str(log), "simq/runs/gone.jsonl"])

    C = dict(delay_ms=30., play_mrad=6., pos_mm=2., zero_mrad=8., low_mm=.5, mu_scale=.85)
    SPOON = dict(object="spoon", pick="P5", goal="P8", turn=90)

    def test_a_try_does_not_depend_on_what_ran_before(self):
        one = lambda t, **k: trial.run(t, CONFIG, self.C, 998000, **k)["hashes"]["final"]
        first = one(TEST)
        one(self.SPOON, options=dict(feel=True))
        self.assertEqual(one(TEST), first)

    def test_the_log_and_the_scene_give_the_try_again(self):
        with tempfile.TemporaryDirectory() as tmp:
            t, log = self.SPOON, Path(tmp) / "x.jsonl"
            r = trial.run(t, CONFIG, self.C, 998000, options=dict(feel=True), stream=log)
            clip = json.loads(json.dumps(dict(log=str(log), scene=record.clean(trial.scene(t, self.C, 998000, trial.nominal_sheet())[0]), final=r["hashes"]["final"], options=r["options"])))
            self.assertTrue(replay.job(dict(clip=clip))["same"])
            other = json.loads(json.dumps(clip))
            other["scene"]["errors"]["play"] += .002
            self.assertFalse(replay.job(dict(clip=other))["same"])
            far = replay.job(dict(clip=dict(clip, final=None)))         # as for the fault, whose run was on the wall clock
            self.assertTrue(far["worked"], far)
            self.assertLess(max(far["rms_mrad"]), 3.)

    def test_clip_6_is_picked_by_its_rule(self):
        """The lowest seed and the first fault while carrying, in whatever order the queue returns them, and whether the try worked or not. A run that stopped
        before its fault was injected shows no fault."""
        row = lambda o, seed, ok: dict(commit="c", record=dict(object=o, seed=seed, first_try=dict(log=f"{o}{seed}", sha256="", scene={}, final="f"), runs=[dict(options={}, delivered=ok, cause="none" if ok else "gripping")]))
        hit = lambda kind, moment, came="carry": dict(options={}, metrics=dict(stop="x", fault=dict(kind=kind, moment=moment, injected_in=came, to_stop_ms=1., ok=True, film=dict(log=kind + moment, sha256="", scene={}))))
        kinds = list(faults.KINDS)
        said = dict(mile=[row("spoon", 212, True), row("block", 212, True), row("block", 211, False), row("spoon", 211, True)],
                    fault=[dict(commit="c", record=dict(runs=[hit(kinds[4], "carrying"), hit(kinds[1], "carrying")])), dict(commit="c", record=dict(runs=[hit(kinds[0], "before_grasp"), hit(kinds[0], "carrying", None), hit(kinds[2], "carrying")]))])
        with mock.patch.object(collect.store, "results", said.__getitem__):
            z = collect.clip6("mile", "fault")["clips"]
        self.assertEqual({k: v["log"] for k, v in z.items()}, {"6-mock-block": "block211", "6-mock-spoon": "spoon211", "6-mock-fault": kinds[1] + "carrying"})
        self.assertFalse(z["6-mock-block"]["worked"])

    def test_the_way_to_feel_is_kept_by_its_rule(self):
        row = lambda way, soft, worked, touch: dict(record=dict(way=way, noise=0., delay_ms=0., soft=soft, worked=worked, clean=0, of=2, why={}, touch_N=touch, table_N=[0., 0.]))
        for rows, best in (([row("player", 1, 2, [4., 12.]), row("control", 2, 2, [5., 6.]), row("none", 2, 2, [0., 0.])], "control"),
                           ([row("player", 1, 1, [4., 5.]), row("control", 1, 2, [4., 14.])], "player")):
            with mock.patch.object(collect.store, "results", lambda b: rows):
                z = collect.feeling("feel")
            self.assertEqual(z["keep"], best)
        self.assertEqual(z["ways"]["control"], dict(worked=2, soft=1, of=2, over_10_N=1, highest_N=14.))


class Judge(unittest.TestCase):
    """The simulated answers are no kinder than the owner's three questions."""
    def said(self, kind="block", end=(.1, 0., .026), lean=0., slides=0., **last):
        up = [0., float(np.sin(np.radians(lean))), float(np.cos(np.radians(lean)))]
        row = lambda t, p, up=(0., 0., 1.): dict(t=t, p=list(p), up=list(up), x=[1., 0., 0.], on=True, fixed=0., moving=0., support=0., table=0.)
        rows = [row(0., (0., 0., .026)), row(1., (0., 0., .080))] + [row(2. + .05 * i, (end[0] + slides * (i - 12), end[1], end[2]), up) for i in range(13)]
        rows[-1].update(last)
        return trial.judge(kind, rows, (.1, 0.))[0]

    def test_what_counts_as_worked(self):
        self.assertTrue(self.said())
        self.assertFalse(self.said(slides=.0005))                       # 10 mm/s when the arm has gone home
        self.assertFalse(self.said("spoon", end=(.1, 0., .031)))        # lies on something
        self.assertFalse(self.said("spoon", lean=3.))                   # one end raised
        self.assertFalse(self.said(lean=5.))
        self.assertFalse(self.said(end=(.121, 0., .026)))
        self.assertFalse(self.said(moving=.5))
        self.assertTrue(self.said("plate", lean=8.))                    # leans on a rail of its rack
        self.assertFalse(self.said("plate", lean=12.))                  # tips out of it

    def test_a_short_knock_is_kept_until_the_next_row(self):
        a, bus, _ = arm()
        bus.power(True)
        bus.clock.t += .3
        bus.advance()
        bus.knock = 14.
        bus.rows.clear()
        bus.clock.t += .1
        bus.advance()
        self.assertEqual([r["table"] for r in list(bus.rows)[:2]], [14., 0.])


class Numbers(unittest.TestCase):
    def test_play_that_the_arm_s_own_weight_hides_stays_possible(self):
        for seed in (1, 2, 3):
            q, zero = calibrate.hidden_touches(dict(zero_mrad=8., play_mrad=12., lean="weight"), seed)
            f = fit.fit_touches(np.array(list(q.values())), list(q))
            self.assertLessEqual(f["play"]["lo"], .012)
            self.assertGreaterEqual(f["play"]["hi"], .012)
            for n, z in zip(("shoulder_lift", "elbow_flex", "wrist_flex", "wrist_yaw_joint"), zero[1:]):
                self.assertTrue(f["zero"][n]["lo"] <= z <= f["zero"][n]["hi"], (seed, n, z, f["zero"][n]))

    def test_a_joint_that_reads_exactly_zero_is_measured_too(self):
        """Hidden arm 46017 of pkg4-horns31: its hand pointed straight ahead at a reading of almost nothing, the step for the slope was as small, and the fit divided by zero."""
        kin, q = trial.kinematics("stock"), player.home(trial.kinematics("stock"))
        table = [(np.r_[q[:5], x], .06, True) for x in (.02, .021)]
        for straight in (0., 1e-13, .03):
            z = fit.roll(table, np.r_[np.zeros(5), straight, 0.], kin)
            self.assertTrue(z["lo"] <= z["value"] <= z["hi"] and .001 < z["hi"] - z["lo"] < .2, z)
        found, _ = fit.first_zeros([(q, 0., False)] * 4, np.zeros(7), kin)
        self.assertTrue(all(np.isfinite([z["lo"], z["hi"]]).all() for z in found.values()))

    def test_one_odd_touch_does_not_spoil_a_zero(self):
        """Hidden arm 212 of pkg4-mile15: three touches at two crosses did not fit the rest, so its wrist flex was thrown away, and the forecast then
        expected 65% where the arm did 20 of 20."""
        c = dict(delay_ms=15, friction_scale=1.5, jaw_zero_mrad=-10, low_mm=-1, mu_scale=.75, play_mrad=12, pos_mm=3, zero_mrad=15)
        with tempfile.TemporaryDirectory() as tmp:
            calibrate.hidden_arm(tmp, c, 212, place_error=np.random.default_rng([212, 9]).uniform(-1., 1., 3) * [.01, .01, .05], moves=False)
            f = fit.fit(tmp)
        touch = f["measured"]["touch"]
        self.assertTrue(1 <= len(touch["odd"]) <= 3, touch["odd"])
        self.assertEqual(touch["touches"], 18 - len(touch["odd"]))
        self.assertLess(touch["misfit"], fit.ODD)
        self.assertLess(touch["zero"]["wrist_flex"]["alone"], .020)
        self.assertNotIn("zero_mrad.wrist_flex", f["unknown"])
        self.assertIn("zero_mrad.wrist_roll", f["unknown"])
        self.assertLess(f["ranges"]["zero_mrad"][1], 20.)
        self.assertFalse([k for k in predict.jobs(f)[0]["assumed"] if k.startswith("zero")])

    def test_a_ranking_of_nothing_is_not_named(self):
        """Ten errors that do nothing still have a first and a last. Only what stands out from results dealt out at random is named."""
        r = np.random.default_rng(3)
        rows = [dict(arm=i, condition={k: float(r.uniform(*v)) for k, v in sweep.WIDE.items()}, clean=0, of=10, why={}) for i in range(200)]
        got = lambda worked: sweep.table_of("b", [dict(status="done", commit="c", record=dict(object="block", code="k", rows=[dict(x, worked=int(worked(x))) for x in rows]))])["objects"]["block"]
        none = got(lambda x: r.binomial(10, .7))
        self.assertGreater(none["effect"][none["order"][0]]["loses"], .02)
        self.assertEqual(none["matters"], [])
        some = got(lambda x: r.binomial(10, .9 if x["condition"]["mu_scale"] > .67 else .4))
        self.assertEqual(some["matters"], ["mu_scale"])

    def test_the_page_follows_the_ranking(self):
        z = lambda **loses: dict(objects=dict(block=dict(chance=0., order=sorted(loses, key=lambda k: -loses[k]), effect={k: dict(loses=v) for k, v in loses.items()})))
        said = lambda **loses: "".join(sweep.first_day(z(**loses)))
        self.assertIn("slow motion before", said(delay_ms=.3, zero_mrad=.2))
        self.assertIn("touches are enough", said(delay_ms=.2, zero_mrad=.3))
        self.assertIn("touches are enough", said(delay_ms=.05, zero_mrad=.02))
        self.assertIn("K5 before", said(mu_scale=.4, low_mm=.3))
        self.assertIn("touches are enough", "".join(sweep.first_day(dict(objects=dict(block=dict(chance=.5, order=["mu_scale"], effect=dict(mu_scale=dict(loses=.4))))))))
        self.assertEqual(said(), "")
        real = " ".join(sweep.first_day(json.loads((checklist.HERE / "results" / "sweep.json").read_text())))
        page = checklist.checklist()
        first = {"sheet K5": page.index("Sheet K5"), "slow motion": page.index("arm.calibrate excite")}
        for thing, tries in (("block", "--object block --owner"), ("spoon", "--object spoon"), ("plate", "--object plate")):
            for what, at in first.items():
                if f"{thing}: {what} before" in real:
                    self.assertLess(at, page.index(tries), real)
        self.assertIn("slow motion before", real)

    def test_another_spoon_is_named_and_not_played(self):
        """arm/results/stand_in.json: a spoon with a thick handle, played without feeling. Sheet K3 names it with its forecast, and says that it is not theirs to choose"""
        z, now = (json.loads((checklist.HERE / "results" / f"{n}.json").read_text()) for n in ("stand_in", "forecast"))
        self.assertEqual((z["code"], z["status"], list(z["objects"])), (trial.plays_hash(), now["status"], ["spoon"]))
        o = z["objects"]["spoon"]
        self.assertEqual((o["options"], predict.OPTIONS["spoon"]), ({}, dict(feel=True)))
        self.assertGreaterEqual(o["size_m"][2], player.THICK)
        self.assertGreater(o["worked"], now["objects"]["spoon"]["worked"])
        self.assertIn(f"it works in {o['worked']} of {o['of']}, but only with another setting. Use it only if the lead engineer says so", checklist.sheets())
        self.assertEqual({p["object"]: p["options"] for p in predict.jobs(options={})}, dict.fromkeys(trial.OBJECTS, {}))

    def test_noisy_load_readings_are_measured_and_said(self):
        """The watches for quiet faults take very noisy load readings for a fault (pkg4-sweep50: from 0.10 of full scale on)."""
        self.assertIn("is fine).", fit.steady(dict(elbow_flex=dict(load_noise=fit.value(.02, .001)))))
        self.assertIn("NOT worth trying", fit.steady(dict(a=dict(load_noise=fit.value(.02, .001)), b=dict(load_noise=fit.value(.08, .001)))))
        with tempfile.TemporaryDirectory() as tmp:
            calibrate.hidden_arm(tmp, dict(load_noise=.03, play_mrad=6.), 81001)
            f = fit.fit(tmp)
        low, high = f["ranges"]["load_noise"]
        self.assertTrue(low <= .03 <= high < .05, (low, high, {n: s["load_noise"] for n, s in f["measured"]["servo"].items()}))

    def test_whether_the_spoon_is_worth_trying(self):
        servo = lambda late, stiff: {n: dict(delay_s=fit.value(late, .01), friction_N_m=fit.value(stiff, .02)) for n in ("elbow_flex", "wrist_flex")}
        self.assertIn("is worth trying", fit.spoon(servo(.10, .13)))
        self.assertIn("NOT worth trying", fit.spoon(servo(.10, .45)))
        self.assertIn("NOT worth trying", fit.spoon(servo(.26, .13)))
        # servos as others have measured them: their friction in N m is larger than the older simulator's, and so is what they push with
        for late, stiff, word in ((40., 1.8, "The spoon is worth trying"), (40., 3.4, "NOT worth"), (150., 1.8, "NOT worth")):
            self.assertIn(word, fit.spoon(servo(.30, .60), dict(P=[16., 16.], late_ms=late, friction=stiff)))

    def test_the_forecast_s_tries_were_not_used_for_tuning(self):
        arms = {a for j in predict.jobs() for a in j["arms"]}
        self.assertFalse(arms & ({*range(1, 201)} | {*range(5000, 7020)}))
        self.assertNotEqual(predict.SEED, 20261222)
        self.assertIn("not used for tuning" if json.loads((trial.HERE / "results" / "forecast.json").read_text())["seed"] != predict.SEED else "The program was not tuned on these tries", checklist.checklist())

    def test_the_joint_check_can_be_practised_without_the_arm(self):
        import sys
        with tempfile.TemporaryDirectory() as tmp:
            answers = "\n" * 16 + "45,3\n" + "\n" * 5
            r = subprocess.run([sys.executable, "-m", "arm.calibrate", "joints", tmp, "--mock"], input=answers, capture_output=True, text=True, cwd=trial.HERE.parent, timeout=120)
            self.assertIn("The touches come next", r.stdout, r.stderr[-800:])
            self.assertIn("REHEARSAL on a mock arm", r.stdout)
            self.assertEqual(json.loads((Path(tmp) / "joints.json").read_text())["source"], "mock")
            self.assertEqual(json.loads((Path(tmp) / "measurements.json").read_text()), checklist.blanks())
            r = subprocess.run([sys.executable, "-m", "arm.calibrate", "joints", tmp, "--owner-at-the-switch"], input=answers, capture_output=True, text=True, cwd=trial.HERE.parent, timeout=120)
            self.assertIn("Use another folder", r.stderr)               # and what was practised can't be taken for a measurement

    def test_touches_give_zeros_and_play(self):
        q, zero = calibrate.hidden_touches(dict(zero_mrad=10., play_mrad=8.), 1, noise=False)
        f = fit.fit_touches(np.array(list(q.values())), list(q))
        for n, z in zip(("shoulder_lift", "elbow_flex", "wrist_flex", "wrist_yaw_joint"), zero[1:]):
            self.assertAlmostEqual(f["zero"][n]["value"], z, delta=.003)
        self.assertAlmostEqual(f["play"]["value"], .008, delta=.001)

    def test_what_was_not_measured_is_unknown(self):
        with tempfile.TemporaryDirectory() as tmp:
            f = fit.fit(tmp)
            self.assertEqual(set(f["ranges"].values()), {None})
            self.assertLessEqual({*simbus.KEYS, "servo"}, set(f["unknown"]))
            self.assertEqual(set(f["ranges"]), {*simbus.KEYS, "roll_mrad", "read_ms", "gain"})
            (Path(tmp) / "measurements.json").write_text(json.dumps(dict(checklist.blanks(), slip=[
                dict(object=o, press_g=1000., pull_g=p) for o, p in (("block", 400.), ("block", 360.), ("block", 440.), ("spoon", 270.), ("spoon", 300.), ("spoon", 330.))])))
            f = fit.fit(tmp)
            np.testing.assert_allclose(f["ranges"]["mu_scale"], [.9, 1.1])
        used = predict.jobs(f, None)[0]
        self.assertEqual(used["ranges"]["pos_mm"], predict.ASSUMED["pos_mm"])
        self.assertNotIn("mu_scale", used["assumed"])
        self.assertFalse(used["calibrated"])

    def test_the_gate(self):
        with self.assertRaisesRegex(setup.Refused, "No prediction"):
            predict.check("/tmp/none.json", CONFIG, "block")
        predict.FOLDER.mkdir(exist_ok=True)
        with tempfile.NamedTemporaryFile("w", dir=predict.FOLDER, suffix=".json") as f:
            f.write("{}")
            f.flush()
            with self.assertRaisesRegex(setup.Refused, "not committed"):
                predict.check(f.name, CONFIG, "block")
        for path in predict.FOLDER.glob("*.json"):          # nothing is frozen before the arm is calibrated
            self.assertEqual(json.loads(path.read_text())["status"], "calibrated")

    def test_a_committed_prediction_opens_the_gate_and_the_runner_plays_it(self):
        """The whole way of a try, with a folder of its own as the repository: refused, committed, played in order, scored."""
        p = dict(status="uncalibrated", jaw="stock", profile="mock", code=trial.plays_hash(), sheet=None, margin=.15, ranges=predict.ASSUMED, objects=dict(
            block=dict(expected_rate=1., twenty_tries_90=[2, 2], options={}, tests=[TEST, dict(TEST, pick="P5", goal="P8")])))
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(predict, "HERE", Path(tmp).resolve() / "arm"), \
                mock.patch.object(predict, "FOLDER", Path(tmp).resolve() / "arm" / "predictions"):
            git = lambda *a: subprocess.run(["git", "-C", tmp, "-c", "user.name=t", "-c", "user.email=t@t", *a], check=True, capture_output=True)
            path = predict.FOLDER / "p.json"
            path.parent.mkdir(parents=True)
            path.write_text(json.dumps(p))
            git("init")
            with self.assertRaisesRegex(setup.Refused, "not committed"):
                predict.check(path, CONFIG, "block")
            git("add", "-A"), git("commit", "-m", "prediction")
            self.assertEqual(predict.check(path, CONFIG, "block"), p)
            with self.assertRaisesRegex(setup.Refused, "own calibration"):
                predict.check(path, setup.check(dict(port="/dev/ttyACM0", labels_read=True, base_fixed=True, profile=setup.mock_profile())), "block")
            a = argparse.Namespace(prediction=str(path), object="block", out=tmp + "/tries", hidden_arm=3, fast=True)
            got = [run.next_try(a, CONFIG, p) for _ in range(3)]
            self.assertEqual([r and r["request"]["test"]["pick"] for r in got], ["P4", "P5", None])
            self.assertEqual([(r["trial"], r["film"]) for r in got[:2]], [("p-block-00", "skipped: mock arm"), ("p-block-01", "skipped: mock arm")])
            self.assertTrue(all(record.read_stream(Path(a.out) / f"{r['trial']}.jsonl")[0]["started_at"] == r["started_at"] < r["ended_at"] for r in got[:2]))
            (Path(a.out) / "p-block-02.jsonl").write_text("")               # the program died during a try
            s = run.score(a.prediction, a.out, p)[0]
            self.assertEqual((s["source"], s["tries"], s["of"], s["broke_off_without_result"]), (["mock"], 2, 2, ["p-block-02"]))
            path.write_text(json.dumps(dict(p, margin=.9)))
            with self.assertRaisesRegex(setup.Refused, "not committed"):
                predict.check(path, CONFIG, "block")

    def test_tries_are_taken_in_order_and_kept(self):
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp) / "p.json").write_text("{}")
            r = dict(delivered=True, source="mock", request=dict(set="p", task="block"), hashes=dict(prediction=run.fingerprint(Path(tmp) / "p.json")))
            (Path(tmp) / "tries.jsonl").write_text(json.dumps(r) + "\n")
            self.assertEqual(len(run.tries(tmp, "x/p.json", "block")[1]), 1)
            self.assertEqual(len(run.tries(tmp, "x/p.json", "spoon")[1]), 0)
            run.same_prediction(tmp, Path(tmp) / "p.json")
            (Path(tmp) / "p.json").write_text("{ }")
            with self.assertRaisesRegex(setup.Refused, "new name"):         # changed after a try, committed or not
                run.same_prediction(tmp, Path(tmp) / "p.json")
            s = run.score(Path(tmp) / "p.json", tmp, dict(margin=.15, status="uncalibrated", objects=dict(block=dict(expected_rate=.8, tests=[0] * 20, twenty_tries_90=[10, 20]))))
            self.assertEqual((s[0]["worked"], s[0]["tries"], s[0]["within_15_points"], s[0]["of_this_file"]), (1, 1, None, False))
        with mock.patch("sys.argv", ["", "try", "--prediction", "p.json", "--object", "block", "--out", "/tmp/elsewhere", "--owner-at-the-switch"]), \
                self.assertRaisesRegex(setup.Refused, "nowhere else"):
            run.main()


if __name__ == "__main__":
    unittest.main()
