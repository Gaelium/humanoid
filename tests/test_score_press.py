"""How hard an article is pressed on its support: small scenes with a known answer, one real run by three readers, and what the tables say about it."""
import contextlib
import copy
import ctypes as ct
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

import control
from rig import g7 as sim, play
from robot.home import state_hash
from score import compare, conditions, controllers, grazes, press, run, sets, table, verdict
from tests.test_score_run import batch
from tests.test_score_verdict import run as made

G = 9.81


def scene(world, *hands, up=0.):
    """A box of 1 kg, 10 cm wide, on a table, and hands: balls on three slides without weight, each pushed with a known force (N, xyz) from a place (m)."""
    balls = "".join(f'<body name="hand{i}" pos="{x} {y} {z}" gravcomp="1"><joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/><joint type="slide" axis="0 0 1"/>'
                    f'<geom name="finger{i}" type="sphere" size=".01" mass=".2" friction="2 .01 .01" condim="4"/></body>' for i, ((x, y, z), _) in enumerate(hands))
    m = mj.MjModel.from_xml_string(f'<mujoco><option timestep=".00025" cone="elliptic" impratio="10"/><default><geom friction=".02 .001 .0001"/></default><worldbody><geom name="table" type="box" size="1 1 .1" pos="0 0 -.1"/>{world}'
                                   f'<body name="article" pos="0 0 {.05 + up}"><freejoint/><geom name="box" type="box" size=".05 .05 .05" mass="1"/></body>{balls}</worldbody></mujoco>')
    v = mj.MjData(m)
    for i, (_, force) in enumerate(hands):
        v.xfrc_applied[m.body(f"hand{i}").id, :3] = force
    return m, v


def read(m, v, steps, compiled):
    """What Press finds in the last 200 of so many steps, and the largest press by hand."""
    own = [g for g in range(m.ngeom) if m.geom(g).name.startswith("finger")]
    bot = SimpleNamespace(m=m, v=v, i=0, dt=m.opt.timestep, mon=SimpleNamespace(robot=set(own)),
                          task=SimpleNamespace(object={m.geom("box").id}, item=v.body("article"), furniture=False, lift=0.))
    p, eye = press.Press(), None
    if compiled:
        lib, physics, why = grazes.library()
        assert why is None, why
        none, same = np.zeros((m.ngeom, m.ngeom), np.uint8), np.arange(m.ngeom, dtype=np.int32)
        eye = grazes.Eye(m=m._address, d=v._address, force=grazes.address(physics.mj_contactForce), bad=none.ctypes.data, own=none.ctypes.data, alias=same.ctypes.data, room=0)
    p.start(bot, eye)
    p.tick("Grip")
    for i in range(1, steps + 1):
        mj.mj_step(m, v)
        if i > steps - 200:
            lib.look(ct.addressof(eye), i) if compiled else p.watch(i)
    return p.found()["press"]


class Scenes(unittest.TestCase):
    def both(self, world, *hands, steps=4000):
        a, b = (read(*scene(world, *hands), steps, compiled) for compiled in (True, False))
        self.assertEqual(a, b)                          # C and numpy, to the last digit that is written
        return a

    def test_a_push_from_above(self):
        z = self.both("", ((0, 0, .111), (0, 0, -20.)))
        self.assertAlmostEqual(z["peak_N"], 20., delta=.05)     # not the weight of 9.81 N
        self.assertEqual((z["thing"], z["part"], z["phase"], z["over_ms"], z["parts"]["grasp"]["touching_ms"]), ("table", "grasp", "Grip", 50., 50.))
        self.assertAlmostEqual(z["weight_N"], G, delta=.001)

    def test_a_corner(self):
        """The floor and the side of a sink: both forces count, and the weight comes off the floor alone."""
        wall = '<geom name="side" type="box" size=".01 .3 .3" pos=".0601 0 .3"/>'
        z = self.both(wall, ((-.03, 0, .111), (0, 0, -8.)), ((-.061, 0, .05), (12., 0, 0)))
        self.assertAlmostEqual(z["peak_N"], 8. + 12., delta=.8)
        self.assertAlmostEqual(z["push_N"], np.hypot(8., 12.), delta=.6)    # all that the two hands do to the box
        self.assertEqual(z["thing"], "table")                               # it carries the weight as well

    def test_a_wall_alone(self):
        z = self.both('<geom name="side" type="box" size=".01 .3 .3" pos=".0601 0 .3"/>', ((-.061, 0, .05), (12., 0, 0)))
        self.assertAlmostEqual(z["peak_N"], 12., delta=.3)

    def test_a_squeeze_is_no_press(self):
        z = self.both("", ((-.061, 0, .05), (30., 0, 0)), ((.061, 0, .05), (-30., 0, 0)))
        self.assertLess(z["peak_N"], .5)
        self.assertEqual(z["over_ms"], 0.)

    def test_a_bump(self):
        """The box comes down 10 mm with a finger on it that pushes with 3 N."""
        a, b = (read(*scene("", ((0, 0, .1205), (0, 0, -3.)), up=.01), 300, compiled) for compiled in (True, False))
        self.assertEqual(a, b)
        self.assertGreater(a["peak_N"], 15.)
        self.assertLess(a["push_N"], .5 * a["peak_N"])
        self.assertLess(a["over_ms"], 25.)

    def test_two_hands(self):
        z = self.both("", ((-.03, 0, .111), (0, 0, -7.)), ((.03, 0, .111), (0, 0, -6.)))
        self.assertAlmostEqual(z["peak_N"], 13., delta=.05)     # each alone stays under the limit

    def test_on_another_object(self):
        """The box stands on two blocks: what it is pressed on is named, and both are added up."""
        z = self.both('<body pos="0 0 -.02"/><geom name="neighbor0" type="box" size=".02 .05 .01" pos="-.03 0 .01"/><geom name="neighbor1" type="box" size=".02 .05 .01" pos=".03 0 .01"/>',
                      ((.02, 0, .15), (0, 0, -20.)), steps=8000)
        self.assertAlmostEqual(z["peak_N"], 20., delta=.3)
        self.assertEqual(z["thing"], "neighbor1")

    def test_an_impossible_overlap(self):
        """The box jumps 20 mm into the table for one step, as the contact model now and then has it, while a finger lies on it with 3 N: thousands of N that nobody pressed. A step
        with 1 mm is no fault, neither is an overlap that stays, nor a real press of 58 N, for which the finger itself sinks into the box."""
        def read_one(depth, compiled, steps=1, at=3900):
            m, v = scene("", ((0, 0, .111), (0, 0, -3.)))
            step = mj.mj_step
            parts, kept = (v.qpos, v.qvel, v.qacc_warmstart), []
            def jump(m, v, n=[0]):
                for x, was in zip(parts, kept):     # the step after it goes on as if nothing had happened
                    x[:] = was
                kept.clear()
                step(m, v)
                n[0] += 1
                if at <= n[0] < at + steps:
                    kept.extend(x.copy() for x in parts)
                    v.qpos[[2, 9]] -= depth        # the finger stays on it
                    mj.mj_forward(m, v)
            with patch.object(mj, "mj_step", jump):
                return read(m, v, 4000, compiled)
        for depth, ms in ((.02, .25), (.001, 0.)):
            a, b = (read_one(depth, compiled) for compiled in (True, False))
            self.assertEqual(a, b)
            self.assertEqual(a["deep_ms"], ms, a)
            self.assertGreater(a["parts"]["grasp"]["touching_ms"], 20.)
        for compiled in (True, False):
            self.assertEqual([read_one(.02, compiled, n)["peak_N"] > 20. for n in (1, 2, 5)], [False, True, True])
        z = self.both("", ((0, 0, .111), (0, 0, -58.)))
        self.assertAlmostEqual(z["peak_N"], 58., delta=.2)
        self.assertEqual(z["deep_ms"], 0.)

    def test_nobody_holds_it(self):
        """A box that falls and lies there, with a hand that only hovers."""
        self.assertEqual(self.both("", ((.5, 0, .5), (0, 0, 0))), dict(press.NOTHING, limit_N=10., weight_N=G))


class Reading(unittest.TestCase):
    def drive(self, compiled=True, leave=None, watch=True, seconds=99.):
        """Mug 1 of dev150, a whole run as a first build. -> (Grazes, final state)"""
        r = sets.request(sets.DEV, 1)
        plan = controllers.known(controllers.brief(r, {}), r["room"])
        e = conditions.Errors(conditions.CONDITIONS["firstbuild"], 1)
        world, z = e.world(r["room"]), grazes.Grazes()
        bot = sim.G7Robot(dict(plan.prog.c, mode="A", seed=2), plan.prog, world=world, zero=e.zero, play=e.play, seed=3, stepper=sim.STEPPERS["c"],
                          observers=(z,) if watch else (), build=conditions.builder(e, r["room"], world))
        player = control.make(plan.prog, bot.spec, bot.kin)

        class Until:
            def __getattr__(self, name):
                return getattr(player, name)

            def step(self, reading):
                if leave is not None and reading.t >= leave and bot.stepper.name == "c":
                    bot.stepper.leave("a test")
                return player.step(reading)
        with contextlib.nullcontext() if compiled else patch.object(grazes, "library", lambda: (None, None, "not built")):
            play.run(bot, Until())
        self.assertEqual(z.eye is not None, watch and compiled and leave is None)
        return z, state_hash(bot.v)

    def test_a_whole_run_by_three_readers(self):
        (a, end), (b, same), (_, plain) = self.drive(), self.drive(compiled=False), self.drive(watch=False)
        self.assertEqual((end, end), (same, plain))             # looking changes no bit
        x, y = (z.press.found(z.unread()) for z in (a, b))
        self.assertEqual(x, y)
        self.assertLessEqual({"grasp", "place"}, set(x["press"]["parts"]))
        self.assertGreater(x["press"]["parts"]["place"]["peak_N"], .5)
        self.assertGreater(x["closing_mm"], 0.)
        a.robot.i += 1
        self.assertEqual(a.press.found(a.unread()), dict(press=None))       # a step that nobody saw

    def test_the_parts_of_a_run(self):
        p = press.Press()
        p.robot = SimpleNamespace(task=SimpleNamespace(lift=0., k="scrubber"))
        for phase, lift, part in (("Enter", 0., "grasp"), ("Grip", .002, "grasp"), ("Lift", .009, "grasp"), ("Lift", .012, "way"), ("Transfer", .1, "way"), ("Place", .1, "place"),
                                  ("Lower", .1, "place"), ("Release", .1, "place"), ("Press", .1, "work"), ("Wipe", .1, "work"), ("+Probe", 0., "grasp"), ("Place", 0., "place"), ("Lower", 0., "grasp")):
            p.phase, p.robot.task.lift = phase, lift
            self.assertEqual(p.part(), part, phase)
        p.robot.task.k, p.robot.task.lift = "bowl", .1          # a bowl has no such work: the name of a phase hides no press
        for p.phase in press.WORK:
            self.assertEqual(p.part(), "place")
        parts = dict(grasp=dict(peak_N=3., push_N=2., over_ms=0., t=1., phase="Grip", thing="table", hands_N=3., touching_ms=9.), work=dict(peak_N=40., push_N=40., over_ms=70.),
                     place=dict(peak_N=12., push_N=6., over_ms=5., t=2., phase="Place", thing="rack", hands_N=12., touching_ms=9.), way=dict(peak_N=11., push_N=9., over_ms=1., t=1.5, phase="Lift", thing="lip", hands_N=11., touching_ms=1.))
        self.assertEqual(press.whole(parts), dict(peak_N=12., push_N=9., over_ms=6., t=2., phase="Place", thing="rack", hands_N=12., part="place"))      # without the work
        self.assertEqual(press.whole(dict(work=parts["work"])), dict(peak_N=0., push_N=0., over_ms=0.))

    def test_heading(self):
        got = [press.heading(t, d) for t, d in (("cup", 170.), ("block", 170.), ("block", 93.), ("bin", 5.), ("rack", 40.), ("drawer", 0.), ("cup", None), ("handoff", 100.))]
        self.assertEqual(got, [170., 10., 87., 5., None, None, None, None])


def pressed(r, n=None, part="grasp", push=None):
    """The record with a press of n N, of which the hands did ``push`` or all; None: nobody has looked."""
    if n is not None and r["executed"]:
        z = dict(peak_N=n, over_ms=5. * (n > 10.), t=5.1, phase="Grip", thing="surface", hands_N=n, push_N=n if push is None else push)
        r["metrics"]["press"] = dict(limit_N=10., weight_N=3., **z, part=part, parts={part: dict(z, touching_ms=20.)})
    return r


def named(runs):
    for i, r in enumerate(runs):
        r["request"].update(index=i, seed=i, salt="s")
        r["metrics"].update(hits=[], hit_count=0)
        verdict.judge(r)
    return runs


class Columns(unittest.TestCase):
    def test_no_verdict_asks_for_it(self):
        for events in ((), [("collision", 4.)], [("place", 16.)], [("disturb", 5.)]):
            for more in ({}, dict(felt=6., accident=None), dict(task="plate", peak_N=9.5)):
                want = made(events, **more)
                for n in (0., 10., 10.01, 400.):
                    got = verdict.judge(pressed(made(events, **more), n))
                    self.assertEqual([got[k] for k in ("delivered_with_touch", "delivered", "strict", "cause")], [want[k] for k in ("delivered_with_touch", "delivered", "strict", "cause")])
                    self.assertEqual(verdict.gentle(got), got["delivered_with_touch"] and n <= 10.)

    def test_not_recorded_is_not_zero(self):
        other = pressed(made(), 3.)
        del other["metrics"]["press"]["push_N"]
        self.assertFalse(verdict.knows_press(other))            # the measure of the first trials
        self.assertTrue(verdict.knows_press(made(press=dict(furniture=True), task="drawer")))
        self.assertEqual([verdict.press_N(r) for r in (made(), pressed(made(), 0.), pressed(made(), 7.), made(refusal="no_path"))], [None, 0., 7., 0.])
        self.assertEqual([verdict.gentle(r) for r in (made(), pressed(made(), 7.), made(refusal="no_path"), made([("place", 16.)]))], [None, True, False, False])

    def table(self, runs):
        with tempfile.TemporaryDirectory() as d:
            got, bad = table.load([batch(d, "a", named(runs))])
        rows = table.summary(got)
        return rows[-1], table.text(rows, got, bad)

    def test_table(self):
        z, text = self.table([pressed(made(), 3.), pressed(made(), 31., push=4.), pressed(made([("place", 16.)]), 50., "place"), made(refusal="no_path")])
        self.assertEqual([z[k] for k in ("n", "with_touch", "gentle", "delivered")], [4, 2, 1, 2])
        self.assertIn("press limit 10 N", text)
        self.assertIn("2 of 3 runs with a loose article went over it (while gripping 1, on the way 0, setting down 1; in 1 of them it only bumped, and the hands never pushed that hard), hardest press 50.0 N (known, none, mug 2: Grip on surface, above the limit for 5 ms)", text)
        self.assertIn('"gentle" leaves out 1 runs of the headline (known, none: 1)', text)
        z, text = self.table([made(), pressed(made(), 31.)])
        self.assertEqual((z["with_touch"], z["gentle"]), (2, None))
        self.assertIn("PRESS NOT RECORDED in 1 of 2 executed runs", text)
        self.assertRegex(text, r"known +none +all +2/2 +not rec\.")
        self.assertIn("PRESS NOT RECORDED in 1 of 1", self.table([made()])[1])

    def test_compare(self):
        soft, hard = (lambda: pressed(made(), 3.)), (lambda: pressed(made(), 31.))
        with tempfile.TemporaryDirectory() as d:
            a, b, old = (batch(d, n, named(rs)) for n, rs in (("a", [soft(), hard(), pressed(made([("place", 16.)]), 3.)]), ("b", [hard(), soft(), soft()]), ("old", [made(), soft(), soft()])))
            read = lambda *names: [compare.runs_of(n) for n in names]
            z = compare.pair(*read(a, b), "none")
            self.assertEqual((z["a"], z["b"], z["gains"], z["losses"], z["gentle"]), (2, 3, 1, 0, dict(a=1, b=2, gains=2, losses=1)))
            self.assertIn("without the runs in which a hand pressed the article above 10 N on what supports it: 1/3 -> 2/3, 2 gained, 1 lost", compare.text(dict(z, names=("a", "b"), comparisons=1)))
            z = compare.pair(*read(a, b), "none", by="gentle")
            self.assertEqual((z["a"], z["b"], z["gains"], z["losses"]), (1, 2, 2, 1))
            self.assertIn("AND NO PRESS ABOVE 10 N, which is not the headline", compare.text(dict(z, names=("a", "b"), comparisons=1)))
            z = compare.pair(*read(a, old), "none")
            self.assertEqual((z["a"], z["b"], z["gentle"]), (2, 3, None))
            self.assertIn("press not recorded for 0 of 3 executed runs of the first and 1 of 3 of the second", compare.text(dict(z, names=("a", "old"), comparisons=1)))
            for names, side in (((a, old), "1 of 3 executed runs of the second"), ((old, a), "1 of 3 executed runs of the first")):
                with self.assertRaisesRegex(ValueError, f"not recorded for {side}.*Not recorded is not zero"):
                    compare.pair(*read(*names), "none", by="gentle")

    def test_the_list(self):
        with tempfile.TemporaryDirectory() as d:
            name, out = batch(d, "a", named([pressed(made(), 3.), pressed(made(), 31., push=4.), made(task="plate", peak_N=22.)])), io.StringIO()
            with patch("sys.argv", ["press", name]), contextlib.redirect_stdout(out):
                press.main()
        self.assertIn("3 simulated runs, press recorded in 2", out.getvalue())
        self.assertIn("mug 1: grasp 31.0 N on surface at 5.100 s in Grip, 5 ms above 10 N, the hands pushed with 4.0 N at most", out.getvalue())
        self.assertRegex(out.getvalue(), r"not recorded in 1\. The old audit.*in 1 of them:\n.*plate 2: 22\.0 N")


if __name__ == "__main__":
    unittest.main()
