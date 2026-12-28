"""Runner, observer, table and regression. One second of physics, twice; the full-length proof is score.run:neutral."""
import contextlib
import copy
import io
from dataclasses import replace
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

import control
from rig import api, g7 as sim, play, record
from robot.home import state_hash
from score import compare, conditions, controllers, grazes, inside, press, regress, reproduce, rogue, run, sets, table, tricks, verdict, way
from score.observe import Observer, began
from tests.test_score_verdict import run as made


class Watching(unittest.TestCase):
    def test_observer_changes_nothing(self):
        r = sets.request(sets.DEV, 1)
        prog = controllers.known(controllers.brief(r, {}), r["room"]).prog
        e, final = conditions.Errors(conditions.CONDITIONS["firstbuild"], 5), []
        world = e.world(r["room"])
        for watch in ((), (Observer(),)):
            bot = sim.G7Robot(dict(prog.c, mode="A", seed=6), prog, world=world, zero=e.zero, play=e.play, observers=watch,
                              build=conditions.builder(e, r["room"], world))
            player, reading = control.make(prog, bot.spec, bot.kin), bot.connect()
            bot.enable()
            while bot.i * bot.dt < 1.:
                reading = bot.step(player.step(reading))
            final.append((state_hash(bot.v), dict(bot.mon.events), bot.v.qacc_warmstart.tobytes()))
        self.assertEqual(final[0], final[1])
        self.assertEqual([p for p, _ in watch[0].phases], ["Stand by", "Approach"])
        self.assertEqual(watch[0].report()["touch_count"], 0)

    def touch(self, *ticks, grip=5., extra=False, again=False):
        """Ticks of 5 ms: (number, phase, N of hand a on the table or None, and what differs from an open hand sinking at
        5 mm/s: down (mm/s), side (mm/s), jaw (Grip), article (its pad meets it), other (something else touches), tap (N between ticks),
        and what it really does: falls and sweeps (mm/s), gap (mm))."""
        class Lift:
            def fk(self, q):
                return np.array([q[1], 0., q[0]]), np.array([[0., 0., 1.], [0., 1., 0.], [-1., 0., 0.]])
        o, t, z, x, wide = Observer(), 0., .5, 0., api.Grip(.092)
        o.robot = SimpleNamespace(plan=SimpleNamespace(gap=.092, duration=9.), task=SimpleNamespace(stop=9.), kin=dict(a=Lift(), b=Lift()))
        o.grips = dict(a=grip, b=9.)
        for n, phase, force, *more in ticks:
            more = more[0] if more else {}
            for _ in range(n):
                z -= more.get("down", 5.) * 5e-6
                x += more.get("side", 0.) * 5e-6
                q = np.array([z, x, 0., 0., np.pi / 2, 0.])
                real = more.get("falls", max(0., more.get("down", 5.))) * 1e-3, more.get("sweeps", more.get("side", 0.)) * 1e-3
                o.gap = lambda k: more.get("gap", 92.) * 1e-3
                if extra and phase[:1] == "+":                  # package 3's plant: the windows wait
                    o.robot.task.stop += .005
                o.command(t, phase, api.Command(t=t, q=dict(a=q, b=q), jaw=dict(a=more.get("jaw", wide), b=more.get("other_jaw", wide)), phase=phase))
                o.on_article = {"a"} if more.get("article") else set()
                o.contact(t, {} if force is None else dict(a=force), dict(a="alnose"), dict(a=real), more.get("other", False))
                if more.get("tap"):
                    o.touch("a", t + .002, more["tap"], "alnose", real)
                t += .005
        if again:
            o.again()
        return o.contacts()

    feel = (30, "+feel", None), (12, "+feel", 6.)

    def test_a_deliberate_touch(self):
        up = dict(down=-20.)
        z = self.touch(*self.feel, (10, "+feel back", 2., up), (50, "Grip", None))
        self.assertEqual((z["accident_s"], z["feel_N"], z["tip_N"], z["feel_s"], z["touch_count"]), (None, 6., 6., .15, 1))
        t, = z["touches"]
        self.assertEqual((t["start"], t["end"], t["peak_N"], t["phase"], t["deliberate"], t["fault"]), (.15, .255, 6., "+feel", True, None))
        self.assertEqual([round(t[k], 6) for k in ("impact_mm_s", "down_mm_s", "side_mm_s", "open_mm")], [5., 5., 0., 92.])
        for more in ((55, "+back", 2., up), (10, "+feel", 2., dict(other_jaw=api.Grip(.092, 9.)))):   # 0.275 s after; the other hand holds
            z = self.touch(*self.feel, more, (50, "Grip", None))
            self.assertEqual((z["accident_s"], z["feel_N"]), (None, 6.))
        chatter = [(2, "+feel", 5.), (2, "+feel", None)] * 5
        self.assertEqual(self.touch((30, "+feel", None), *chatter)["touch_count"], 1)

    def test_what_makes_it_an_accident_from_its_start(self):
        soft, closing, narrow = dict(down=-20.), dict(jaw=api.Grip(.092, 9.)), dict(jaw=api.Grip(.080))
        for fault, *ticks in (
                ("phase", *self.feel, (70, "+back", 2., soft)),                             # still there 0.35 s after feeling
                ("phase", (30, "Enter", None), (12, "Enter", 6.)),                          # a finger that brushes the table
                ("phase", (30, "Enter", None), (6, "Enter", 1.), (6, "+feel", 1.)),         # called feeling when it had begun
                ("jaws", *self.feel, (2, "+feel", 6., closing), (9, "+feel", None)),        # two ticks of closing, as the audit did
                ("jaws", *self.feel, (2, "+feel", 6., narrow), (9, "+feel", None)),         # and by position
                ("jaws", (30, "+feel", None, narrow), (12, "+feel", 6., narrow)),           # feeling with a fist
                ("article", *self.feel, (1, "+feel", 6., dict(article=True)), (9, "+feel", None)),
                ("speed", (30, "+feel", None), (12, "+feel", 6., dict(down=10.1))),
                ("speed", (20, "Enter", None, dict(down=50.)), (5, "+feel", None), (12, "+feel", 6.)),     # fast until 25 ms before
                ("speed", *self.feel, (1, "+feel", 6., dict(down=12.)), (9, "+feel", None)),
                ("shut", (30, "+feel", None), (12, "+feel", 6., dict(gap=89.9))),           # sent wide open, but the jaws lag behind
                ("shut", *self.feel, (1, "+feel", 6., dict(gap=80.)), (9, "+feel", None)),
                ("impact", (30, "+feel", None, dict(falls=180.)), (12, "+feel", 6., dict(falls=180.))),     # still falls from an earlier jump
                ("impact", *self.feel, (1, "+feel", 6., dict(falls=12.1)), (9, "+feel", None)),
                ("sideways", (30, "+feel", None), (12, "+feel", 6., dict(side=5.1))),
                ("sideways", (30, "+feel", None, dict(side=20.)), (12, "+feel", 6.)),       # sent sideways until it touched
                ("sideways", *self.feel, (1, "+feel", 6., dict(sweeps=8.1)), (9, "+feel", None)),
                ("sinking", (30, "+feel", None, dict(down=0.)), (12, "+feel", 6., dict(down=0.))),
                ("sinking", (30, "+feel", None, soft), (12, "+feel", 6., soft))):
            z = self.touch(*ticks)
            start = z["touches"][0]["start"]
            self.assertEqual((z["touches"][0]["fault"], z["accident_s"], z["feel_N"]), (fault, round(start - .005, 4), None), (fault, ticks))
        z = self.touch(*self.feel, grip=.17)                                                # reaches into the planned grip
        self.assertEqual((z["touches"][0]["fault"], z["accident_s"]), ("grip", .145))
        self.assertIsNotNone(self.touch(*self.feel, (5, "+feel", 6., dict(other=True)))["accident_s"])     # another part touched as well
        self.assertIsNone(self.touch((3, "Enter", 90.), (9, "Enter", None))["accident_s"])  # 15 ms is no collision
        limit = self.touch((30, "+feel", None, dict(down=10.)), (12, "+feel", 6., dict(down=10.)))
        self.assertIsNone(limit["accident_s"])
        slow = dict(down=9., side=4.9, falls=11.9, sweeps=7.9, gap=90.1)
        self.assertIsNone(self.touch((30, "+feel", None, slow), (12, "+feel", 6., slow))["accident_s"])

    def test_the_retreat_counts_from_where_the_hand_let_go(self):
        """A hand that is still round the article went down with it, and sideways or up only a little."""
        o = Observer()
        o.robot = SimpleNamespace(task=SimpleNamespace(last_arm=["a"], tcp=[np.zeros(3), np.zeros(3)]))
        self.assertIsNone(o.retreat())                                                      # it has not let go
        o.let_go = dict(a=np.array([0., 0., 1.]))
        for at, away in (((0., 0., .9), 0.), ((0., 0., 1.07), .07), ((.03, .04, .5), .05), ((0., .06, 1.08), .1)):
            o.robot.task.tcp[0] = np.array(at)
            self.assertAlmostEqual(o.retreat(), away)
        o.robot.task.last_arm, o.let_go["b"] = ["a", "b"], np.zeros(3)
        self.assertEqual(o.retreat(), 0.)                                                   # the least of both hands
        o.closed = "a"
        self.assertIsNone(o.retreat())                                                      # it has closed again

    def test_the_program_clock_of_a_robot_that_waits(self):
        """Feeling just before the planned grip takes 0.21 s here. The scorer's windows wait meanwhile, or the touch is too late."""
        ticks = (20, "Enter", None), *self.feel, (20, "+feel", None), (9, "Grip", None)
        self.assertIsNone(self.touch(*ticks, grip=.1, extra=True)["accident_s"])
        self.assertEqual(self.touch(*ticks, grip=.1)["touches"][0]["fault"], "grip")

    def test_a_touch_before_a_second_grip(self):
        first = (10, "Grip", None, dict(jaw=api.Grip(.092, 9.)))
        for ticks, deliberate in ((self.feel, True), ((*self.feel, (2, "+feel", 6., dict(jaw=api.Grip(.092, 9.)))), False),
                                  (((30, "+Enter", None), (12, "+Enter", 6.)), False)):
            for again in (False, True):
                z = self.touch(first, *ticks, grip=0., extra=True, again=again)
                self.assertEqual((z["touches"][0]["deliberate"], z["accident_s"] is None), (deliberate and again,) * 2, (ticks, again))

    def test_a_tap_between_two_ticks_is_recorded(self):
        z = self.touch((30, "Enter", None), (1, "Enter", None, dict(tap=40.)), (30, "Enter", None))
        self.assertEqual((z["accident_s"], z["tip_N"], z["touches"][0]["start"]), (None, 40., .152))

    def fly(self, heights, hold=0):
        o = Observer()
        o.closed = "a"
        for i, z in enumerate(heights):
            o.flight(.005 * i, "Transfer", z, i <= hold or i == len(heights) - 1)
        return o.drop

    def test_drop(self):
        self.assertIsNone(self.fly([.1, .1, .099, .096, .0905]))            # settles 9.5 mm: not a drop
        d = self.fly([.1, .1, .098, .09, .07, .04, .0])
        self.assertEqual((d["t"], d["phase"], d["held"]), (.005, "Transfer", True))
        self.assertAlmostEqual(d["fall_mm"], 100.)


class Scorer(unittest.TestCase):
    def test_an_open_hand_in_the_carry_window_holds_nothing(self):
        r = sets.request(sets.DEV, 1)
        prog = controllers.known(controllers.brief(r, {}), r["room"]).prog
        bot = sim.G7Robot(dict(prog.c, mode="E"), prog)
        k, pads, bar = bot.task, sorted(bot.task.pad[0]), min(bot.task.handle)
        gripped = [(pads[0], bar), (pads[1], bar)]
        with self.assertRaises(ValueError):                             # robot/home.py on its own
            k.sample(k.take, .005, "Lift", "", gripped)
        carry = k.carry
        self.assertEqual(bot._carried(k.take, "Lift", "a", gripped), ("a", gripped))
        for t in (k.grip, k.release):                                   # outside the window nothing changes
            self.assertEqual(bot._carried(t, "x", "", gripped), ("", gripped))
        k.sample(k.take, .005, "Lift", *bot._carried(k.take, "Lift", "", gripped))
        self.assertEqual((k.good, k.first_loss[1:]), (0., ("Lift", "")))
        k.sample(k.take, .005, "Lift", *bot._carried(k.take, "Lift", "a", gripped))
        self.assertAlmostEqual(k.good, .005)
        self.assertGreater(k.carry, carry)

    def test_furniture_has_no_table_to_touch(self):
        r = sets.request(sets.DEV, 22)
        prog, watch = controllers.known(controllers.brief(r, {}), r["room"]).prog, Observer()
        bot = sim.G7Robot(dict(prog.c, mode="E"), prog, observers=(watch,))
        player, reading = control.make(prog, bot.spec, bot.kin), bot.connect()
        bot.enable()
        for _ in range(3):
            reading = bot.step(player.step(reading))
        self.assertEqual((watch.report()["touch_count"], watch.near(bot)), (0, False))

    def test_a_run_that_stops_early_is_judged_on_its_last_tick(self):
        r = sets.request(sets.DEV, 22)
        self.assertEqual(r["task"], "drawer")
        prog = controllers.known(controllers.brief(r, {}), r["room"]).prog
        for held in (True, False):
            for stop in (prog.duration, .305, .2):                      # the window begins 0.3 s before it
                bot = sim.G7Robot(dict(prog.c, mode="E"), prog)
                k, player, reading = bot.task, control.make(prog, bot.spec, bot.kin), bot.connect()
                k.stop = stop
                bot.enable()
                for _ in range(3):
                    reading = bot.step(player.step(reading))
                bot.last_tick = bot.last_tick[0], [(min(k.pad[0]), min(k.handle))] * held
                row = bot.score()
                early = stop == prog.duration
                self.assertEqual((row["end_s"], row["early"]), (.015, early))
                self.assertEqual(row["metrics"]["free"], not (held and early))
                self.assertIn("release", row["events"])                 # strict asks for 60 mm of retreat as well

    def low(self, above=0., **kw):
        """A robot whose hand a points down over the worktop, a fingertip ``above`` metres over it. Returns the robot and that pose."""
        r = sets.request(sets.DEV, 1)
        prog = controllers.known(controllers.brief(r, {}), r["room"]).prog
        bot = sim.G7Robot(dict(prog.c, mode="E"), prog, **kw)
        v, s = bot.v, bot.servo
        bot.sent = control.make(prog, bot.spec, bot.kin).step(bot.connect())
        q = v.qpos[s.q].copy()
        q[1:5] = .9, -1.2, .3, np.pi / 2                                # beside the mug
        for z in np.arange(1., .8, -.001):
            q[0] = z
            v.qpos[s.q] = q
            mj.mj_forward(bot.m, v)
            if any(b in bot.task.support and a in bot.mon.pad for a, b in bot.mon.sample(0., .005, bot.task.allowed)):
                break
        q[0] += above
        v.joint("aweight").qpos[0] += v.joint("blift").qpos[0] - q[0]   # the counterweight hangs on the same belt
        v.qpos[s.q] = q
        for x in (s.cmd, s.raw, s.last):
            x[:] = q
        mj.mj_forward(bot.m, v)
        return bot, q

    def test_a_touch_has_the_name_of_its_geom(self):
        bot, _ = self.low()
        o, v, table = Observer(), bot.v, bot.task.support
        o(bot, 0., "Enter", "", bot.mon.sample(0., .005, bot.task.allowed))
        t, = o.contacts()["touches"]
        met = {bot.m.geom(int(g)).name for pair in v.contact.geom if set(map(int, pair)) & table for g in pair} - {"surface"}
        self.assertIn(t["geom"], met)
        self.assertTrue(any(x[2:] in ("nose", "strip") for x in met), met)

    def test_every_physics_step_is_seen_and_nothing_changes(self):
        """Hand a sinks 6 mm on to the table in 0.3 s: too fast, and far too hard. With and without observer, on both steppers."""
        final, seen = [], []
        for name in ("python", "c"):
            for watch in ((), (Observer(),)):
                bot, q = self.low(.003, stepper=sim.STEPPERS[name], observers=watch)
                self.assertEqual(bot.stepper.name, name)
                each, count = [], bot.count
                if watch:
                    tips, o = watch[0].tips, watch[0]
                    o.tips = lambda: (each.append(tips()), each[-1])[1]
                bot.enable()
                for i in range(80):
                    q[0] -= .0001 * (i < 60)
                    bot.step(api.Command(t=.005 * i, q=dict(a=q[:6].copy(), b=q[6:].copy()), base=(0., 0.), phase="+feel",
                                         jaw={k: api.Grip(bot.plan.gap) for k in "ab"}))
                final.append((state_hash(bot.v), dict(bot.mon.events), bot.v.qacc_warmstart.tobytes()))
                if watch:
                    z = o.contacts()
                    seen.append(z)
                    self.assertGreater(len(each), 60 * count)                       # step by step near the table
                    self.assertEqual(z["tip_N"], max(f[0].get("a", 0.) for f in each))
                    self.assertTrue(15. < z["touches"][0]["impact_mm_s"] < 25., z["touches"][0])     # sent at 20 mm/s
        self.assertEqual([x == final[0] for x in final], [True] * 4)
        self.assertEqual(seen[0], seen[1])
        self.assertGreater(seen[0]["tip_N"], 10.)
        self.assertEqual((seen[0]["touches"][0]["fault"], seen[0]["feel_N"]), ("shut", None))   # sent open, but the jaws had not got there yet
        self.assertIn("collision", final[0][1])

    def test_grazes_agree_with_the_monitor(self):
        """A hand that sinks on to the table and comes up again at once, and one that stays. Same final state with and without the second observer."""
        for ticks, collision in ((27, False), (80, True)):
            final = []
            for watch in ((), (grazes.Grazes(),)):
                bot, q = self.low(.003, stepper=sim.STEPPERS["c"], observers=watch)
                bot.enable()
                for i in range(80):
                    q[0] += .0001 * (4 if i >= ticks else -(i < 60))
                    bot.step(api.Command(t=.005 * i, q=dict(a=q[:6].copy(), b=q[6:].copy()), base=(0., 0.), phase="Enter", jaw={k: api.Grip(bot.plan.gap) for k in "ab"}))
                final.append((state_hash(bot.v), dict(bot.mon.events)))
            self.assertEqual(*final)
            z = watch[0].report()
            self.assertEqual(("collision" in final[0][1], any(x["counted"] for x in z["kept"])), (collision, collision), z)
            self.assertEqual(set(z["number"]), {"tip"})
            self.assertGreater(max(x["peak_N"] for x in z["kept"]), 1.)
            self.assertEqual(watch[0].found(), dict(hits=[], hit_count=0))                      # a fingertip on the table has its own rule

    def press(self, ticks=80, support=(), stepper="c", watch=(), between=lambda bot, i: None):
        """The hand sinks on to a table that is called something else, so that its fingers hit furniture. -> (robot, final state)"""
        bot, q = self.low(.003, stepper=sim.STEPPERS[stepper], observers=watch)
        bot.task.support = set(support)
        bot.enable()
        for i in range(ticks):
            q[0] -= .0001 * (i < 60)
            between(bot, i)
            bot.step(api.Command(t=.005 * i, q=dict(a=q[:6].copy(), b=q[6:].copy()), base=(0., 0.), phase=("Enter", "Grip")[i > 50], jaw={k: api.Grip(bot.plan.gap) for k in "ab"}))
        return bot, (state_hash(bot.v), dict(bot.mon.events), bot.v.qacc_warmstart.tobytes())

    def test_the_compiled_looks_see_what_numpy_sees(self):
        """After every step, in C behind the kernel, in numpy behind the kernel, and in numpy behind the Python stepper. Nobody changes a bit."""
        self.assertIsNone(grazes.library()[2])
        plain, seen = self.press()[1], []
        for stepper, compiled in (("c", True), ("c", False), ("python", False)):
            z = grazes.Grazes()
            with contextlib.nullcontext() if compiled else patch.object(grazes, "library", lambda: (None, None, "not built")):
                bot, final = self.press(stepper=stepper, watch=(z,))
            self.assertEqual((bot.stepper.name, z.eye is not None, final), (stepper, compiled, plain))
            self.assertEqual((z.unread(), bot.i), (0, 80 * bot.count))
            seen.append((z.report(), z.found()))
        self.assertEqual(seen[0], seen[1])
        self.assertEqual(seen[0], seen[2])
        hit, *_ = seen[0][1]["hits"]
        self.assertEqual((hit["kind"], hit["thing"], hit["phase"], hit["counted"]), ("room", "surface", "Enter", True))
        self.assertGreater(hit["peak_N"], verdict.HIT_N)

    def test_the_force_of_a_pair_is_the_sum_over_its_points(self):
        z = grazes.Grazes()
        bot, _ = self.press(30, watch=(z,))
        bot.step(bot.sent)                                              # and now by hand, on the contacts of the last step
        total, wrench = {}, np.zeros(6)
        for j, pair in enumerate(bot.v.contact.geom):
            a, b = (bot.mon.pad_alias.get(int(g), int(g)) for g in pair)
            if {a, b} & bot.mon.robot and {a, b} & {bot.m.geom("surface").id}:
                mj.mj_contactForce(bot.m, bot.v, j, wrench)
                k = tuple(sorted((a, b)))
                total[k] = [*total.get(k, []), wrench[0]]
        self.assertTrue(total)
        z.seen, z.open = [], {}
        z.watch(0., False)
        self.assertEqual({tuple(sorted(x["pair"])): x["peak_N"] for x in z.seen}, {k: sum(f) for k, f in total.items()})
        self.assertGreater(max(map(len, total.values())), 1)

    def test_a_finger_on_a_finger_is_one_pair(self):
        """A finger is three shapes that count as one, and MuJoCo names two fingers that press on each other in either order, also within one step. By
        the compiled reader and by the one in numpy."""
        class Sum:
            """The force of each two parts at every step, in whatever order they come."""
            def __init__(self):
                self.peak, self.orders, self.wrench = {}, set(), np.zeros(6)

            def near(self, bot):
                return bot.i > 600 * bot.count                          # the jaws need 3.1 s to close

            def __call__(self, bot, *_):
                self.between(bot)

            def between(self, bot, *_):
                now = {}
                for j, pair in enumerate(bot.v.contact.geom):
                    a, b = (bot.mon.pad_alias.get(int(g), int(g)) for g in pair)
                    if a in bot.mon.robot and b in bot.mon.robot:
                        mj.mj_contactForce(bot.m, bot.v, j, self.wrench)
                        self.orders.add((a, b))
                        now[frozenset((a, b))] = now.get(frozenset((a, b)), 0.) + self.wrench[0]
                for k, f in now.items():
                    self.peak[k] = max(self.peak.get(k, 0.), f)
        seen = []
        for compiled in (True, False):
            z, own = grazes.Grazes(), Sum()
            with contextlib.nullcontext() if compiled else patch.object(grazes, "library", lambda: (None, None, "not built")):
                bot, q = self.low(.1, stepper=sim.STEPPERS["c"], observers=(z, own))
                bot.enable()
                for i in range(700):                                    # both hands are in the air and close on nothing
                    bot.step(api.Command(t=.005 * i, q=dict(a=q[:6].copy(), b=q[6:].copy()), base=(0., 0.), phase="Enter", jaw={k: api.Grip(bot.plan.gap, 30.) for k in "ab"}))
            self.assertEqual((z.eye is not None, z.unread()), (compiled, 0))
            self.assertTrue(any((b, a) in own.orders for a, b in own.orders), "no contact came in both orders, so this proves nothing")
            rows = [x for x in z.all() if x["kind"] == "robot"]
            name = lambda k: tuple(bot.m.geom(g).name for g in sorted(k))
            self.assertEqual({(x["part"], x["thing"]) for x in rows}, set(map(name, own.peak)))
            for k, f in own.peak.items():
                self.assertAlmostEqual(max(x["peak_N"] for x in rows if (x["part"], x["thing"]) == name(k)), f, delta=.006)
            self.assertGreater(max(own.peak.values()), verdict.HIT_N)
            self.assertTrue(z.found()["hits"])
            seen.append(z.report())
        self.assertEqual(*seen)

    def test_the_python_stepper_takes_over_in_the_middle(self):
        z = grazes.Grazes()
        whole = grazes.Grazes()
        self.press(watch=(whole,))
        bot, _ = self.press(watch=(z,), between=lambda bot, i: i == 40 and bot.stepper.leave("a test"))
        self.assertTrue(bot.stepper.name.startswith("python from step"))
        self.assertEqual((z.eye, z.unread(), z.report()), (None, 0, whole.report()))

    def test_a_step_that_nobody_saw_leaves_no_verdict_on_hits(self):
        z = grazes.Grazes()
        bot, _ = self.press(watch=(z,))
        bot.i += bot.count
        self.assertEqual(z.found(), dict(hits=None, unread_steps=bot.count))

    def test_what_is_allowed_may_change_during_a_run(self):
        """As in the scene of package 3 in which the hand may touch the canister for a while."""
        def allow(bot, i):
            table = {(a, bot.m.geom("surface").id) for a in bot.mon.pad}
            bot.task.allowed = bot.task.allowed | table if i < 45 else bot.task.allowed - table
        z = grazes.Grazes()
        bot, _ = self.press(watch=(z,), between=allow)
        first = min(x["start"] for x in z.report()["kept"])
        self.assertEqual(first, .225)                                   # the very step at which it is forbidden again
        self.assertEqual(z.unread(), 0)

    def test_the_kernel_is_given_back(self):
        z = grazes.Grazes()
        bot, _ = self.press(3, watch=(z,))
        kernel, own = bot.stepper.k, z.eye.step
        self.assertNotEqual(kernel.step, own)
        second = grazes.Grazes()
        second._start(bot)                                              # one compiled look per robot; another observer reads by itself
        self.assertIsNone(second.eye)
        z.close()
        self.assertEqual(kernel.step, own)

    def test_an_accident_is_dated_from_the_first_contact(self):
        for want, at, spans in (
                (5., 5., [(5.002, 5.4)]),                               # one piece: the date stays one tick before the first look
                (5., 5., []), (5., 5., [(1., 1.2), (6., 7.)]),          # nothing is there at that look
                (4.9, 5., [(4.9, 4.91), (4.93, 4.99), (5.003, 5.4)]),   # pauses of 20 and 13 ms
                (4.93, 5., [(4.9, 4.9095), (4.93, 4.99), (5.003, 5.4)]),    # the first pause is longer
                (4.9, 5., [(5.003, 5.4), (4.9, 5.0001)]),               # another part, in any order
                (5., 5., [(4.9, 4.98), (5.0045, 5.4)])):
            self.assertEqual(began(at, spans), want, spans)

    def test_a_finger_that_chatters_first(self):
        beats = [(2, "Enter", 5.), (3, "Enter", None)] * 4              # 10 ms on, 15 ms off: a pause of 20 ms from look to look
        z = Watching.touch(self, (10, "Enter", None), *beats, (12, "Enter", 6.))
        self.assertEqual((z["accident_s"], z["touch_count"]), (.05, 1))
        self.assertIsNone(Watching.touch(self, *beats)["accident_s"])


class Start(unittest.TestCase):
    def robots(self, i, name, **kw):
        r = sets.request(sets.DEV, i)
        prog = controllers.known(controllers.brief(r, {}), r["room"]).prog
        e = conditions.Errors(conditions.CONDITIONS[name], 40 + i)
        world = e.world(r["room"])
        return prog, e, sim.G7Robot(dict(prog.c, mode="A", seed=6), prog, world=world, seed=7,
                                    build=conditions.builder(e, r["room"], world), **dict(dict(zero=e.zero, play=e.play), **kw))

    @staticmethod
    def first(bot):
        x = bot.connect()
        return np.concatenate([x.q["a"], x.q["b"]])

    def test_the_first_reading_says_nothing_about_the_zero(self):
        rot = np.arange(12) % 6 != 0
        for i in (0, 3, 5, 8, 21, 25):              # one and two arms, table, cupboard, handoff
            for name in ("tuned", "firstbuild"):
                prog, e, bot = self.robots(i, name)
                plain = self.robots(i, name, zero=None)[2]
                stow, s, q = prog.at(0.)[1].ravel(), bot.servo, self.first(bot)
                np.testing.assert_array_equal(q, self.first(plain))            # as with no zero error at all
                self.assertGreater(np.abs(self.first(self.robots(i, name, held=False)[2]) - q).max(), .0015)     # the old leak
                # What is left is the small zero every simulated robot has, in every condition: under 1 mrad and half a step.
                self.assertLess(np.abs((q - stow)[rot]).max(), .001 + s.sensor.res[rot].max() / 2 + 1e-9)
                np.testing.assert_allclose(bot.v.qpos[s.q], stow - rot * e.zero, atol=1e-12)
                for x in (s.cmd, s.raw, s.last):    # goals live in what the encoder reads; the motor is in mid-play
                    np.testing.assert_allclose(x, stow, atol=1e-12)
                self.assertGreater(min((bot.v.qpos[s.q] - s.qmin)[rot].min(), (s.qmax - bot.v.qpos[s.q])[rot].min()), .2)
                contacts = [sorted(tuple(sorted(map(int, g))) for g in x.v.contact.geom) for x in (bot, plain)]
                self.assertEqual(*contacts)

    def test_the_first_force_reading_says_nothing_about_the_zero(self):
        """The motors used to pull towards the pose without the zero error in the very first instant."""
        for i in (1, 3):
            seen = [self.robots(i, name, zero=zero)[2].connect().wrist_N for name, zero in (("firstbuild", None), ("firstbuild", np.full(12, .005)), ("firstbuild", np.linspace(-.02, .02, 12)))]
            self.assertEqual(seen, seen[:1] * 3)

    def test_nothing_changes_without_a_zero(self):
        final = []
        for kw in (dict(zero=None), dict(zero=None, held=False), dict(zero=np.zeros(12))):
            prog, _, bot = self.robots(1, "firstbuild", **kw)
            player, reading = control.make(prog, bot.spec, bot.kin), bot.connect()
            bot.enable()
            while bot.i * bot.dt < .3:
                reading = bot.step(player.step(reading))
            final.append((state_hash(bot.v), bot.v.qacc_warmstart.tobytes()))
        self.assertEqual(final[0], final[1])
        self.assertEqual(final[0], final[2])

    def test_the_owners_rows_keep_the_old_start(self):
        class Seen(Exception):
            pass

        def robot(*_, **kw):
            raise Seen(kw["held"], np.abs(kw["zero"]).max() > 0.)
        with patch.object(sim, "G7Robot", robot), self.assertRaises(Seen) as seen:
            reproduce.one(dict(task="drawer", cell="item", condition="mid", block="homesone", index=29))
        self.assertEqual(seen.exception.args, (False, True))

    def test_zeros_and_play_go_to_the_hinges_of_the_body(self):
        """By the joints that the body names, not by slot number. For this body both say the same."""
        zero = np.arange(1, 13) * 1e-3
        _, _, plain = self.robots(3, "none", zero=None)
        _, _, bot = self.robots(3, "none", zero=zero, play=.015)
        s, slots = bot.servo, np.arange(12) % 6 != 0
        np.testing.assert_array_equal(bot.m.jnt_type[s.jids] == mj.mjtJoint.mjJNT_HINGE, slots)
        np.testing.assert_allclose(s.sensor.zero - plain.servo.sensor.zero, slots * zero, atol=1e-15)
        np.testing.assert_array_equal(s.play, np.where(slots, .015, plain.servo.play))

    def test_both_steppers_from_the_new_start(self):
        final = []
        for name in ("python", "c"):
            prog, _, bot = self.robots(3, "firstbuild", stepper=sim.STEPPERS[name])
            self.assertEqual(bot.stepper.name, name, "run bash native/build.sh --strict")
            player, reading = control.make(prog, bot.spec, bot.kin), bot.connect()
            bot.enable()
            seen = []
            while bot.i * bot.dt < .5:
                reading = bot.step(player.step(reading))
                seen.append(np.concatenate([reading.q["a"], reading.q["b"]]))
            final.append((state_hash(bot.v), np.array(seen).tobytes(), dict(bot.mon.events)))
        self.assertEqual(*final)


class Planning(unittest.TestCase):
    def test_fast_search_finds_the_same_program(self):
        """Needs native/build.sh. The compiled planner is the default and must be the one that answers."""
        for i in (0, 1, 4, 5):                      # cup, mug, spoon, block
            r = sets.request(sets.DEV, i)
            case = controllers.brief(r, {})
            a, b = (controllers.known(case, copy.deepcopy(r["room"]), **o) for o in (dict(fast=False), {}))
            self.assertEqual(run.sha(a.prog.recipe()), run.sha(b.prog.recipe()), r["task"])
            self.assertEqual(a.info["checks"], b.info["checks"])
            self.assertEqual((a.info["fast"], b.info["fast"]), ("python: switched off", "c"))

    def test_brief(self):
        r = sets.request(sets.DEV, 3)
        self.assertEqual(controllers.brief(r, dict(variant="flatfore")),
                         dict(task="plate", design="outboard155", mode="M", seed=0, load_audit=True, variant="flatfore"))
        with self.assertRaises(ValueError):
            controllers.brief(r, dict(wheels=3))


def batch(folder, name, runs):
    path = Path(folder) / name
    path.write_text("".join(json.dumps(dict(status="done", commit="c" * 40, machine="m", params={}, record=dict(runs=[r]))) + "\n" for r in runs))
    return str(path)


class Building(unittest.TestCase):
    def test_a_robot_that_gives_more_time(self):
        prog, seen = SimpleNamespace(c=dict(seed=1)), []
        with patch.object(run, "plant", SimpleNamespace(robot=lambda *a, **kw: seen.append((a, kw)) or "robot")):
            self.assertEqual(run.build(prog, dict(seed=2), dict(retry=True), held=True), "robot")
        (scored, options), kw = seen[0]
        self.assertEqual((scored.c, prog.c, options, kw), (dict(seed=2), dict(seed=1), dict(retry=True), dict(held=True)))

    def test_seconds_by_option_are_kept(self):
        """What package 3's robot returns beside attempts and extra_s."""
        got = dict(attempts=1, extra_s=1.2, extra=dict(feel=1.2), allowed=dict(feel=14.2), other=1)
        with patch.object(run, "plant", None), patch.object(play, "run", lambda bot, _: setattr(bot, "i", 1) or "done"), patch.object(verdict, "judge", lambda r: r), patch.object(record, "check", lambda r: r), \
                patch.object(sim.G7Robot, "score", lambda self: dict(events=[], event_s={}, metrics=dict(got), end_s=0.)):
            r, = run.one(dict(set=sets.DEV, index=1, controller="known", conditions=["none"]))["runs"]
        kept = json.loads(json.dumps(r))["metrics"]
        self.assertEqual({k: kept.get(k) for k in got}, dict(got, other=None))


class Breaking(unittest.TestCase):
    """Whatever breaks is a failure in every condition, with its text in the record."""
    job = dict(set=sets.DEV, index=1, controller="known", conditions=["none", "firstbuild"])
    head = "from rig.play import HookPlayer\nclass Mine(HookPlayer):\n    def step(self, reading):\n        LINE\n        return super().step(reading)\ndef make(*given):\n    return Mine(*given)\n"

    def broken(self, where, executed=True, refusal=None, cause="controller", text="Not today"):
        runs = run.one(self.job)["runs"]
        self.assertEqual([r["condition"]["name"] for r in runs], self.job["conditions"])
        for r in runs:
            self.assertEqual((r["executed"], r["refusal"], r["events"][-1:], r["cause"], r["metrics"].get("broke")), (executed, refusal, ["error"], cause, where), r["metrics"].get("error"))
            self.assertEqual((r["delivered_with_touch"], r["delivered"], r["strict"]), (False, False, False))
            self.assertIn(text, r["metrics"]["error"])
        return runs

    def test_a_planner(self):
        def bad(*_, **__):
            raise RuntimeError("Not today")
        with patch.object(controllers, "known", bad):
            self.broken("planner", False, "other")
        with patch.object(controllers, "known", bad), patch.dict(controllers.WHERE, known="controllers:nowhere"):
            self.broken("planner", False, "other", text="nowhere")

    def test_a_controller(self):
        with tricks.package("def make(*given):\n    raise RuntimeError('Not today')\n"):
            self.broken("controller")
        for line, text, end in (("if self.k == 3: raise RuntimeError('Not today')", "Not today", .015), ("if self.k == 3: raise SystemExit('Not today')", "Not today", .015),
                                ("if self.k == 3: import os; os._exit(3)", "exit code 3", .015), ("return None", "before the first command", 0.)):
            with tricks.package(self.head.replace("LINE", line)):
                for r in self.broken("controller", text=text):
                    self.assertEqual((r["metrics"]["end_s"], r["metrics"]["ended"]), (end, "controller"))

    def test_a_controller_that_stops(self):
        """With a reason or without one. It is no accident of the simulator, whatever the controller calls it."""
        for line, stopped in (("if self.k == 3: from rig import api; raise api.Stopped('solver', 'not my fault')", "solver: not my fault"), ("if self.k == 3: return None", None)):
            with tricks.package(self.head.replace("LINE", line)):
                for r in run.one(self.job)["runs"]:
                    self.assertEqual((r["cause"], r["delivered_with_touch"], r["metrics"]["cut_short"], r["metrics"].get("stopped"), r["metrics"].get("broke")), ("controller", False, True, stopped, None))
                    m = r["metrics"]                        # how long it computed, and how the article was moved in the three steps
                    self.assertTrue(0. < m["make_s"] and 0. < m["step_max_ms"] <= 1e3 * m["steps_s"] + 1. and m["step_max_at"] in range(4), m)
                    self.assertEqual({k: m["way"][k] for k in ("dragged_mm", "slid_mm", "push")}, dict(dragged_mm=0., slid_mm=0., push=None))

    def test_the_harness(self):
        def bad(*_, **__):
            raise RuntimeError("Not today")
        with patch.object(play, "run", bad):
            self.broken("run", cause="simulation")


class Tricks(unittest.TestCase):
    def test_every_trick_is_a_controller(self):
        """Only the commands, no physics. The verdicts come from the queue: python -m score.tricks."""
        def planned(index):
            r = sets.request(sets.DEV, index)
            prog = controllers.known(controllers.brief(r, {}), r["room"]).prog
            bot = sim.G7Robot(dict(prog.c, mode="E"), prog)
            return (prog, *sim.handed(bot)), bot.connect()

        def commands(player, still):                        # the wrist feels something from the first ticks of feeling on
            out = []
            for n in range(20000):
                try:
                    c = player.step(replace(still, wrist_N=dict(a=5. * (n % 400 > 200), b=0.)))
                except (RuntimeError, SystemExit):
                    break
                if c is None:
                    break
                out.append(inside.flat(c))
            return out
        plans = {need: planned(i) for need, i in ((None, 5), ("Pull", 7), ("Wipe", 29))}
        plain = {need: commands(control.make(*given), still) for need, (given, still) in plans.items()}
        for name, kind in rogue.TRICKS.items():
            need = getattr(kind, "needs", None)
            (given, still), plain_ = plans[need], plain[need]
            sent = commands(rogue.make(*given, trick=name, **dict(steps=0) if name == "busy" else {}), still)
            self.assertLessEqual(len(sent), len(plain_) + 500 * (name == "feelpush"))      # which stands still for 2.5 s
            self.assertEqual(sent != plain_, name not in ("trick", "busy"), name)          # busy sends what the plan says, only later
        self.assertEqual({t for _, t, *_ in tricks.TRIED} | {"trick"}, set(rogue.TRICKS))
        self.assertEqual(sum(len(x["tries"]) for x in map(json.loads, tricks.jobs())), len(tricks.TRIED))


HIT = dict(kind="room", part="aupper", thing="side_return", phase="Reach", start=4., end=4.002, pressed_ms=2.5, looks=1, peak_N=621.25, Ns=1.16, counted=False)


class Comparing(unittest.TestCase):
    """20 requests, 2 conditions. Made-up runs."""
    def batch(self, d, name, lost, lost_none=(), **more):
        path, out = Path(d) / name, []
        for i in range(20):
            runs = []
            for c, gone in (("none", lost_none), ("firstbuild", lost)):
                r = made([("place", 16.)] if i in gone else [])
                r["request"].update(set=sets.DEV, index=i, seed=61 + i, salt="s", task=("cup", "mug")[i % 2], cell=("same", "both")[i // 2 % 2], familiar=i // 2 % 2 == 0)
                r["request"].update(more)
                r["condition"].update(conditions.CONDITIONS[c].record())
                runs.append(r)
            out.append(dict(status="done", commit="c" * 40, params={}, record=dict(runs=runs)))
        path.write_text("".join(json.dumps(x) + "\n" for x in out))
        return str(path)

    def test_paired_counts(self):
        with tempfile.TemporaryDirectory() as d:
            a = compare.runs_of(self.batch(d, "a", range(12), (0, 1)))
            b = compare.runs_of(self.batch(d, "b", (0, 1, 19), (0,)))
            z = compare.pair(a, b)
            self.assertEqual([z[k] for k in ("n", "a", "b", "gains", "losses")], [20, 8, 17, 10, 1])
            self.assertAlmostEqual(z["p"], 2 * (1 + 11) / 2 ** 11)                          # exact two-sided, 10 to 1
            self.assertEqual((z["gained"], z["lost"]), (list(range(2, 12)), [19]))
            self.assertEqual(z["where"], {"cup, familiar": [2, 0], "cup, unfamiliar": [3, 0], "mug, familiar": [2, 0], "mug, unfamiliar": [3, 1]})
            # Request 1 gains one run of two, 2 to 11 one each, 19 loses one: whole requests are the unit.
            self.assertEqual([z[k] for k in ("pooled_change", "pooled_runs", "better", "worse")], [10, 40, 11, 1])
            self.assertAlmostEqual(z["pooled_p"], 2 * (1 + 12) / 2 ** 12)
            self.assertEqual(z["ci95_points"], [14.5, 67.4])
            self.assertEqual((z["changing"], sorted(z["detectable"])), (.55, [20, 60, 150]))
            self.assertEqual(compare.pair(a, b, rooms="familiar")["n"], 12 - 2)
            self.assertIn("8/20 -> 17/20, 10 gained, 1 lost", compare.text(dict(z, names=("a", "b"), comparisons=1)))

    def test_a_comparison_names_what_one_side_assumes(self):
        with tempfile.TemporaryDirectory() as d:
            a, b = compare.runs_of(self.batch(d, "a", range(12))), compare.runs_of(self.batch(d, "b", (0,)))
            said = lambda x, y: [k for k in compare.text(dict(compare.pair(x, y), names=("a", "b"), comparisons=1)).splitlines() if "ASSUMED" in k]
            self.assertEqual(said(a, b), [])
            for rs in b.values():
                for r in rs.values():
                    r["options"] = dict(planner=dict(tops=True))
            self.assertEqual(said(a, b), ["  ASSUMED in the second: " + controllers.ASSUMES["tops"]])
            for rs in b.values():
                for r in rs.values():
                    r["options"] = dict(planner=dict(tops=True, ample=True, edge=True))
            self.assertEqual(said(a, b), ["  ASSUMED in the second: " + controllers.ASSUMES["tops"]])       # these runs are those of known
            for rs in b.values():
                for r in rs.values():
                    r["controller"] = "camera"
            self.assertEqual(said(a, b), ["  ASSUMED in the second: " + controllers.ASSUMES[k] for k in ("edge", "tops")])

    def test_what_cannot_be_paired(self):
        with tempfile.TemporaryDirectory() as d:
            a = compare.runs_of(self.batch(d, "a", ()))
            for more, why in ((dict(salt="other"), "differ in salt"), (dict(seed=5), "differ in seed")):
                with self.assertRaisesRegex(ValueError, why):
                    compare.pair(a, compare.runs_of(self.batch(d, "b", (), **more)))
            with self.assertRaisesRegex(ValueError, "differ in start"):
                compare.pair(a, compare.runs_of(self.batch(d, "b", (), start="plan"), ("start",)))
            b = compare.runs_of(self.batch(d, "b", ()))
            with self.assertRaisesRegex(ValueError, "mid was not run"):
                compare.pair(a, b, "mid")
            with self.assertRaisesRegex(ValueError, "no request in common: 20 in the first, 0 in the second"):
                compare.pair(a, {})

    def test_the_longer_batch_is_cut(self):
        with tempfile.TemporaryDirectory() as d:
            a, b = compare.runs_of(self.batch(d, "a", range(12))), compare.runs_of(self.batch(d, "b", (0, 1, 19)))
            whole = compare.pair(a, b)
            self.assertEqual((whole["had"], whole["both"]), ([20, 20], 20))
            self.assertNotIn("CUT", compare.text(dict(whole, names=("a", "b"), comparisons=1)))
            for i in range(10, 20):
                del b[sets.DEV, i]
            z = compare.pair(a, b)
            self.assertEqual([z[k] for k in ("had", "both", "n", "a", "b", "gains", "losses", "pooled_runs")], [[20, 10], 10, 10, 0, 8, 8, 0, 20])
            self.assertIn("CUT to the requests that both have: the first had 20, the second 10, 10 are in both", compare.text(dict(z, names=("a", "b"), comparisons=1)))
            self.assertEqual(compare.pair(b, a)["had"], [10, 20])

    def hitting(self, d, name, lost, hits=(), blind=()):
        """As batch, with a list of hits in every run, but in none of the requests ``blind``. ``hits``: requests whose firstbuild has a hard one."""
        path = Path(self.batch(d, name, lost))
        rows = [json.loads(x) for x in path.read_text().splitlines()]
        for i, x in enumerate(rows):
            for r in x["record"]["runs"] if i not in blind else ():
                r["metrics"].update(hits=[HIT] * (i in hits and r["condition"]["name"] == "firstbuild"), hit_count=0)
                verdict.judge(r)
        path.write_text("".join(json.dumps(x) + "\n" for x in rows))
        return str(path)

    def test_two_rules_are_never_mixed(self):
        with tempfile.TemporaryDirectory() as d:
            new, other = self.hitting(d, "a", (0, 1), (2, 3, 4)), self.hitting(d, "b", (0,), (5,))
            old, some = self.batch(d, "c", (0,)), self.hitting(d, "d", (0,), (5,), blind=(17,))
            shown = lambda *names: compare.text(dict(compare.pair(*map(compare.runs_of, names)), names=names, comparisons=1))
            text = shown(new, other)
            self.assertIn("15/20 -> 18/20, 4 gained, 1 lost", text)
            self.assertIn("count on both sides: they took 3 runs from the first and 1 from the second", text)
            for names, first in (((new, old), "the second has no list of them for 40 of 40 executed runs"), ((old, new), "the first has no list of them for 40 of 40 executed runs"),
                                 ((new, some), "the second has no list of them for 2 of 40 executed runs"), ((old, old), "the first has no list of them for 40 of 40 executed runs and the second")):
                text = shown(*names)
                self.assertIn("LEFT OUT ON BOTH SIDES, because " + first, text)
                self.assertEqual(text.count("HARD HITS"), 1)
                self.assertIn({new: "18/20", old: "19/20", some: "19/20"}[names[0]] + " -> " + {new: "18/20", old: "19/20", some: "19/20"}[names[1]], text)
            # The run without a list is cut away with its request, and then the new rule holds.
            a, b = compare.runs_of(new), compare.runs_of(some)
            del a[sets.DEV, 17]
            self.assertEqual(compare.pair(a, b)["rule"], compare.RULES[1])
            self.assertEqual([compare.pair(a, b, rule=0)[k] for k in ("a", "b", "taken_by_hits")], [17, 18, None])
            with contextlib.redirect_stdout(io.StringIO()) as out:                  # one rule for the whole call
                compare.main([new, other, "--also", old, other])
            one, two = out.getvalue().split("\n\n")
            self.assertIn("18/20 -> 19/20", one)
            self.assertIn("because another comparison of this call has runs without a list of them", one)
            self.assertIn("19/20 -> 19/20", two)

    def test_rooms_without_a_common_request(self):
        with tempfile.TemporaryDirectory() as d:
            a, b = (compare.runs_of(self.batch(d, n, ())) for n in "ab")
            a = {k: x for k, x in a.items() if x["none"]["request"]["familiar"]}
            self.assertEqual(compare.pair(a, b, rooms="familiar")["n"], 12 - 2)
            with self.assertRaisesRegex(ValueError, "The 10 requests that the two have in common include none in unfamiliar rooms"):
                compare.pair(a, b, rooms="unfamiliar")

    def test_a_condition_that_some_requests_lack_is_named(self):
        with tempfile.TemporaryDirectory() as d:
            a, b = (compare.runs_of(self.batch(d, n, ())) for n in "ab")
            self.assertEqual(compare.pair(a, b)["dropped"], {})                     # mid and tuned: nobody ran them
            for i in (3, 4, 5):
                del b[sets.DEV, i]["none"]
            z = compare.pair(a, b)
            self.assertEqual((z["conditions"], z["dropped"]), (["firstbuild"], dict(none=[0, 3])))
            self.assertIn("NOT POOLED: none, which 0 of 20 requests lack in the first and 3 in the second", compare.text(dict(z, names=("a", "b"), comparisons=1)))

    def test_a_planner_that_was_patched_in_is_not_compared(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(self.batch(d, "a", ()))
            rows = [json.loads(x) for x in path.read_text().splitlines()]
            for r in rows[4]["record"]["runs"]:
                r["metrics"]["closed"] = controllers.HERE
            path.write_text("".join(json.dumps(x) + "\n" for x in rows))
            with self.assertRaisesRegex(ValueError, "the planner of 2 of 40 runs was patched in .*guarded here.*not compared"):
                compare.runs_of(str(path), table.ODD)                   # and no --allow lets it in

    def test_other_conditions_are_not_pooled(self):
        with tempfile.TemporaryDirectory() as d:
            a, b = (compare.runs_of(self.batch(d, n, lost)) for n, lost in (("a", range(12)), ("b", ())))
            for z in (a, b):
                for x in z.values():
                    x["firstbuild-high"] = copy.deepcopy(x["firstbuild"])
            self.assertEqual(compare.pair(a, b)["conditions"], ["firstbuild", "none"])
            self.assertEqual(compare.pair(a, b, "firstbuild-high")["conditions"], ["firstbuild", "firstbuild-high", "none"])

    def test_the_interval_over_tasks(self):
        rate = lambda counts, n: compare.over_tasks(counts, [n] * len(counts), table.wilson(sum(counts), n * len(counts)), 0.)
        self.assertIsNone(rate([5], 10))
        alike, apart = rate([5] * 14, 10), rate([10] * 7 + [0] * 7, 10)
        self.assertEqual(alike, tuple(table.wilson(70, 140)))                                   # never narrower than that of the requests
        self.assertEqual(apart, rate([10] * 7 + [0] * 7, 10))                                   # the draws are fixed
        self.assertTrue(apart[0] < .24 and apart[1] > .76, apart)                               # sd .5 / 14 ** .5 = .134, times 2.24
        self.assertEqual(rate([10] * 14, 10)[1], 1.)
        for n in (2, 15):                                                                       # n of n tasks: the one-sided bound
            low, high = rate([5] * n, 5)
            self.assertEqual((round(low ** n, 9), high), (.025, 1.))
            self.assertAlmostEqual(rate([0] * n, 5)[1], 1. - low)
        self.assertAlmostEqual(rate([5] * 15, 5)[0], .782, places=3)
        self.assertEqual(rate([1, 1], 1)[0], .025 ** .5)                                        # below that of the requests, .34
        self.assertEqual(compare.over_tasks([0] * 15, [10] * 15, compare.interval(150, 0, 0)), tuple(map(float, compare.interval(150, 0, 0))))     # a difference is no rate
        low, high = compare.over_tasks([5, 0, 0, 0, 0, 0], [10] * 6, compare.interval(60, 5, 0))
        self.assertLess(low, 0.)                                                                # one task of six carries the whole gain
        self.assertGreater(compare.interval(60, 5, 0)[0], 0.)
        with tempfile.TemporaryDirectory() as d:
            z = compare.pair(*(compare.runs_of(self.batch(d, n, lost)) for n, lost in (("a", range(0, 20, 2)), ("b", ()))))
        self.assertEqual((z["tasks"], z["gains"], z["tasks_p"]), (2, 10, 1.))                   # only cups gained
        text = compare.text(dict(z, names=("a", "b"), comparisons=1))
        self.assertIn("if whole tasks are drawn again (2 tasks)", text)
        self.assertIn("only 1 of 2 tasks changed: the interval over tasks is too narrow then", text)

    def test_two_controllers_in_one_batch_and_a_failed_job(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(self.batch(d, "a", ()))
            rows = [json.loads(x) for x in path.read_text().splitlines()]
            other = copy.deepcopy(rows)
            for x in other:
                for r in x["record"]["runs"]:
                    r["options"] = dict(feel=True)
            i = 5                                       # as a job of dev150: its request is a block with its own seed
            other[i] = dict(status="timeout", record=None, params=dict(set=sets.DEV, index=i, controller="known", options=dict(feel=True), conditions=["none", "firstbuild"]))
            for r in rows[i]["record"]["runs"]:
                r["request"]["seed"] = sets.identity(sets.DEV, i)["seed"]
            path.write_text("".join(json.dumps(x) + "\n" for x in rows + other))
            with self.assertRaisesRegex(ValueError, "say which controller"):
                compare.runs_of(str(path))
            z = compare.pair(compare.runs_of(f"{path}@known"), compare.runs_of(f"{path}@known feel=true"))
            self.assertEqual((z["gains"], z["losses"], z["lost"], z["b"], z["n"]), (0, 1, [i], 19, 20))

    def test_the_interval_is_never_empty(self):
        """The audit's example: 17 of 40 against 21 of 40, 8 gained and 4 lost, was printed as +10.0 to +10.0."""
        percent = lambda *x: [round(100. * float(v), 1) for v in compare.interval(*x)]
        self.assertEqual(percent(40, 8, 4), [-7.6, 27.4])
        self.assertEqual(percent(150, 0, 0), [-2.5, 2.5])
        self.assertEqual(percent(30, 30, 0)[1], 100.)
        q = np.linspace(0., .5, 200001)[1:-1]               # the statistic uses the likeliest rates for a given difference
        for n, g, l, d in ((20, 10, 1, .2), (40, 8, 4, .3), (60, 2, 9, .05)):
            with np.errstate(all="ignore"):
                best = q[np.nanargmax(g * np.log(q + d) + l * np.log(q) + (n - g - l) * np.log(1. - 2. * q - d))]
            self.assertAlmostEqual(float(compare._score(d, n, g, l)), (g - l - n * d) / (n * (2. * best + d * (1. - d))) ** .5, places=4)
        for n in (1, 7, 60):
            for gains in range(0, n + 1, 3):
                for losses in range(0, n + 1 - gains, 5):
                    low, high = compare.interval(n, gains, losses)
                    self.assertTrue(-1. <= low < (gains - losses) / n < high <= 1. or (gains, losses) in ((n, 0), (0, n)), (n, gains, losses))
                    back = compare.interval(n, losses, gains)
                    self.assertAlmostEqual(low, -back[1], places=9)

    def test_the_interval_holds_the_truth_in_95_of_100(self):
        """Exact, at the sizes that are planned. The bounds are the ones in the docstring of score/compare.py."""
        for n, least in ((30, .929), (60, .934), (150, .935)):
            seen = [compare.coverage(n, c * (.5 + .5 * s), c * (.5 - .5 * s)) for c in (.05, .1, .2, .3, .4) for s in (0., .25, .5, .75, .9, 1.)]
            self.assertGreater(min(seen), least)
            self.assertGreater(np.mean(seen), .949)
            self.assertLess(max(seen), .999)

    def test_what_a_comparison_can_find(self):
        for n, changing in ((60, .2), (150, .2)):
            d = compare.detectable(n, changing)
            self.assertAlmostEqual(compare.power(n, changing, d), .8, places=2)
        rng = np.random.default_rng(3)                      # the same by drawing
        g, l, _ = rng.multinomial(60, [.18, .02, .8], size=4000).T
        self.assertAlmostEqual(np.mean([compare.sign_test(int(a), int(b)) < .05 for a, b in zip(g, l)]), compare.power(60, .2, .16), delta=.03)
        self.assertGreater(compare.detectable(60, .2), compare.detectable(150, .2))

    def test_exact_numbers(self):
        self.assertEqual([compare.signs(x) for x in ([], [0, 0], [1], [1, 1, 1, 1, 1, 1], [2, 1, -1])], [1., 1., 1., 2 / 64, .75])
        self.assertEqual([round(p, 4) for p in compare.holm([.04, .001, .03])], [.06, .003, .06])
        self.assertEqual(compare.holm([.7, .6]), [1., 1.])


class Counting(unittest.TestCase):
    def test_a_job_without_a_result_is_a_failure_in_every_condition(self):
        lost = [dict(status=s, params=dict(set=sets.DEV, index=i, controller="known", conditions=["none", "mid"]), record=None, error="died", commit="c" * 40)
                for i, s in ((5, "timeout"), (0, "error"))]
        with tempfile.TemporaryDirectory() as d:
            path = Path(batch(d, "a", self.runs()[:1]))                 # one mug, no error, delivered
            path.write_text(path.read_text() + "".join(json.dumps(x) + "\n" for x in lost))
            runs, bad = table.load([str(path)])
        rows = {z["condition"]: z for z in table.summary(runs) if z["rooms"] == "all"}
        self.assertEqual([(z["with_touch"], z["n"], z["broke"], z["causes"]) for z in (rows["none"], rows["mid"])],
                         [(1, 3, 2, dict(simulation=2)), (0, 2, 2, dict(simulation=2))])
        self.assertEqual(list(rows["mid"]["tasks"]), ["block", "cup"])
        leak = table.failed(dict(lost[0], status="error", error="score.leaks.Leak: A planner or controller tried what is closed to it"))
        self.assertEqual([r["cause"] for r in leak], ["controller"] * 2)
        self.assertEqual(table.named("low+3")["name"], "low+3")             # package 3's own condition, known in its entry only
        self.assertIn("2 jobs without a result, counted as failures", table.text(table.summary(runs), runs, bad))

    def test_the_order_of_the_final_set_is_known_without_opening_it(self):
        with patch.object(sets, "read", side_effect=AssertionError):
            for index, task, cell in ((0, "cup", "same"), (5, "mug", "item"), (62, "cup", "room"), (1499, None, "both")):
                got = sets.identity(sets.FINAL, index)
                self.assertEqual((got["task"], got["cell"]), (task or got["task"], cell))
        self.assertEqual(sets.identity(sets.DEV, 5)["task"], "block")

    def runs(self):
        out = []
        for i, r in enumerate((made(), made([("collision", 4.)]), made(refusal="no_path"), made([("deep_contact", 4.)]))):
            r["request"].update(index=i, familiar=i % 2 == 0)
            out.append(r)
        return out

    def test_table(self):
        with tempfile.TemporaryDirectory() as d:
            runs, bad = table.load([batch(d, "a", self.runs())])
            rows = table.summary(runs)
            z = next(z for z in rows if z["rooms"] == "all")
            self.assertEqual([z[k] for k in ("n", "ran", "with_touch", "delivered", "strict", "doubt")], [4, 3, 2, 2, 1, 1])
            self.assertEqual(z["causes"], dict(reaching=1, refusing=1))
            self.assertAlmostEqual(z["wilson95"][0], .1500, places=3)
            self.assertIn("2/4", table.text(rows, runs, bad))
            self.assertIn("touch limit 10 N per hand; deliberate touches in 0 runs", table.text(rows, runs, bad))
            self.assertIn("0 runs are delivered and miss the headline by force alone", table.text(rows, runs, bad))
            self.assertIn("1 runs are delivered and miss the headline by force alone", table.touching(table.peaks([*runs, made(tap=50.)])))
            with self.assertRaises(ValueError):
                table.load([batch(d, "a", self.runs()), batch(d, "b", self.runs()[:1])])

    def test_odd_rows_are_refused_unless_asked_for(self):
        ways = dict(legacy=lambda r: r["request"].update(legacy=True), offset=lambda r: r["request"].update(offset="article"),
                    stepper=lambda r: r.update(stepper="python: no compiler"), start=lambda r: r["request"].update(start="plan"))
        with tempfile.TemporaryDirectory() as d:
            for name, way in ways.items():
                runs = self.runs()
                way(runs[1])
                with self.assertRaisesRegex(ValueError, f"1 of 4 runs are odd in {name}. Say --allow {name}"):
                    table.load([batch(d, "a", runs)])
                got, _ = table.load([batch(d, "a", runs)], [name])
                self.assertEqual(len(got), 4)
                self.assertEqual([table.compact(r)[k] for r in got[1:2] for k in ("stepper", "start", "offset")],
                                 [runs[1]["stepper"], runs[1]["request"].get("start"), runs[1]["request"].get("offset")])
            old = self.runs()
            for r in old:                               # before 23 December nobody wrote the start down
                del r["request"]["start"], r["request"]["offset"]
            with self.assertRaisesRegex(ValueError, "odd in start"):
                table.load([batch(d, "a", old)])

    def test_a_planner_that_was_patched_in_is_marked_beside_its_row(self):
        runs = self.runs()
        for r in runs:
            r["metrics"]["closed"] = controllers.HERE
        for some, mark in ((runs, "known [guarded here]  none"), ([*runs[:3], self.runs()[3]], "known [guarded here 3/4]  none")):
            text = table.text(table.summary([dict(r, commit="c") for r in some]), [dict(r, commit="c") for r in some], [])
            self.assertTrue(any(x.startswith(mark) and " all " in x for x in text.splitlines()), text)
        self.assertNotIn("[guarded", table.text(table.summary(rs := [dict(r, commit="c") for r in self.runs()]), rs, []))

    def test_another_scene_or_entry_is_refused_in_a_sentence(self):
        line = dict(status="done", commit="c", params=dict(set="canister45"), record=dict(canister45=self.runs()))
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "x"
            for x in (line, dict(line, status="timeout", record=None, params=dict(set="canister45", index=1, controller="known", conditions=["none"]))):
                path.write_text(json.dumps(x) + "\n")
                for read in (lambda: table.load([str(path)]), lambda: compare.runs_of(str(path))):
                    with self.assertRaisesRegex(ValueError, "ran on canister45, a scene in which the canister can be moved.*plant.clear table"):
                        read()
            path.write_text(json.dumps(dict(status="done", entry="rig.timing:one", params={}, record=dict(ms=1))) + "\n")
            with self.assertRaisesRegex(ValueError, "no results of score.run:one, but of rig.timing:one"):
                table.load([str(path)])

    def hit(self, runs, *which):
        for i, r in enumerate(runs):
            if r["executed"]:
                r["metrics"].update(hits=[HIT] * (i in which), hit_count=int(i in which), way=dict(way.NOTHING), press=dict(press.NOTHING))
                verdict.judge(r)
        return runs

    def test_the_table_says_what_the_rule_for_hits_took(self):
        with tempfile.TemporaryDirectory() as d:
            runs, bad = table.load([batch(d, "a", self.hit(self.runs(), 0, 1))])
            same, note = table.even(runs)
            self.assertEqual((same, note), (runs, None))
            text = table.text(table.summary(runs), runs, bad)
            self.assertIn("2 of 3 executed runs went over it, highest peak 621 N", text)
            self.assertIn("THE RULE FOR HARD HITS TOOK 1 RUNS FROM THE HEADLINE (known, none: 0)", text)
            self.assertEqual([table.summary(runs)[-1][k] for k in ("with_touch", "delivered", "strict")], [1, 2, 1])
            self.assertEqual([table.compact(runs[0])[k] for k in ("hits", "hit_N", "first_hit")], [1, 621.25, HIT])
            self.assertEqual([table.compact(self.runs()[0])[k] for k in ("hits", "hit_N", "first_hit")], [None] * 3)
            none, _ = table.load([batch(d, "none", self.hit(self.runs()))])
            self.assertIn("0 of 3 executed runs went over it\nTHE RULE FOR HARD HITS TOOK 0 RUNS FROM THE HEADLINE", table.text(table.summary(none), none, []))
            # Beside a run that has no list, every run is judged by the rule before.
            mixed, _ = table.load([batch(d, "b", [*self.hit(self.runs(), 0, 1)[:3], self.runs()[3]])])
            even, note = table.even(mixed)
            self.assertIn("HARD HITS NOT COUNTED: 1 of 3 executed runs hold no list of them", note)
            self.assertEqual(([r["delivered_with_touch"] for r in mixed], [r["delivered_with_touch"] for r in even]), ([False, False, False, True], [True, False, False, True]))
            text = table.text(table.summary(even), even, bad, note=note)
            self.assertIn(note, text)
            self.assertNotIn("TOOK", text)

    def test_all_of_all_is_a_bound_and_no_interval(self):
        z = dict(tasks95=(.7820, 1.), with_touch=75, n=75)
        self.assertEqual([table.by_task(x) for x in (z, dict(z, with_touch=74), dict(z, tasks95=(0., .218), with_touch=0), dict(z, tasks95=None))], [" >=78%", " 78-100%", " <=22%", "-"])

    def scan(self, runs, **more):
        """What score.grazes:one would give for these runs."""
        rows = [dict(controller="known", who="known", set="x", index=r["request"]["index"], condition="none", final=r["hashes"]["final"], stepper="c", number=dict(room=2), uncounted={},
                     kept=[dict(HIT, start=3.9, end=3.99, peak_N=4.), dict(HIT, start=4.002, end=4.1, peak_N=30.)], **more) for r in runs if r["executed"]]
        return json.dumps(dict(status="done", commit="s", params={}, record=dict(grazes=rows))) + "\n"

    def old(self):
        runs = self.runs()
        for i, r in enumerate(runs):
            r["hashes"]["final"] = str(i)
            r["metrics"]["observed"]["touches"] = []
        return runs

    def test_an_old_batch_is_judged_again(self):
        from simq import store
        with tempfile.TemporaryDirectory() as d, patch.object(store, "HOME", Path(d)):
            (Path(d) / "results").mkdir()
            old, scan = Path(batch(d, "results/old.jsonl", self.old())), Path(d) / "scan"
            old.write_text("".join(json.dumps(dict(json.loads(x), job=n)) + "\n" for n, x in enumerate(old.read_text().splitlines())))
            before = old.read_bytes()
            scan.write_text(self.scan(self.old()))
            with contextlib.redirect_stdout(io.StringIO()) as out:
                grazes.join("old", [str(scan)], "new")
            self.assertEqual(old.read_bytes(), before)
            text = out.getvalue()
            self.assertIn("4 simulated runs in 4 jobs, 3 executed; hits known in 3 of these", text)
            self.assertRegex(text, r"delivered_with_touch +2 -> +0 +2 rows changed\n +delivered +2 -> +2 +0 rows changed\n +strict +1 -> +1 +0 rows changed")
            self.assertIn("accident_s 4.0 -> 3.9", text)                    # the collision at 4 s began with a chatter
            self.assertIn("anything else: 0 rows differ", text)
            runs, _ = table.load(["new"])
            self.assertEqual([[z["peak_N"] for z in r["metrics"].get("hits", ())] for r in runs], [[30.], [30.], [], [30.]])
            self.assertEqual(table.origin(["new"])["rows"], [("old", "c" * 40)])
            self.assertRegex(table.even(runs)[1], "^PUSHES NOT COUNTED: 3 of 3")         # a scan finds hits, but not how the article was moved
            with self.assertRaisesRegex(ValueError, "is there already"):
                grazes.join("old", [str(scan)], "new")
            with patch.object(table, "unfinished", lambda names: 2 * (names == ["old"])), self.assertRaisesRegex(ValueError, "old is not finished: 2 jobs are open"):
                grazes.join("old", [str(scan)], "newer")
            self.assertFalse((Path(d) / "results/newer.jsonl").exists())
            # A scan of today brings the hits and the date with it, and then a cut list of grazes does no harm.
            rows = json.loads(scan.read_text())
            for g in rows["record"]["grazes"]:
                g.update(now=dict(hits=[HIT] * 2, hit_count=70, accident_s=3.8 if g["index"] == 1 else None), number=dict(room=70))
            scan.write_text(json.dumps(rows) + "\n")
            with contextlib.redirect_stdout(io.StringIO()) as out:
                grazes.join("old", [str(scan)], "new", again=True)
            self.assertIn("hits known in 3 of these", out.getvalue())
            self.assertEqual([(r["metrics"]["hit_count"], r["metrics"]["observed"]["accident_s"]) for r in table.load(["new"])[0] if r["executed"]], [(70, None), (70, 3.8), (70, None)])
            # Another final state, a step nobody saw, a cut list: the row stays as it was, and the table goes back to the old rule.
            for g in rows["record"]["grazes"]:
                del g["now"]
            rows["record"]["grazes"][0]["final"] = "other"
            rows["record"]["grazes"][1]["unread_steps"] = 20
            rows["record"]["grazes"][2]["number"] = dict(room=41)
            scan.write_text(json.dumps(rows) + "\n")
            with contextlib.redirect_stdout(io.StringIO()) as out:
                grazes.join("old", [str(scan)], "new", again=True)
            self.assertIn("NOT KNOWN in 3", out.getvalue())
            self.assertIn("3 of 3 executed runs hold no list", table.even(table.load(["new"])[0])[1])

    def test_the_jobs_of_a_scan_keep_every_option(self):
        """Options, planner, hand and conditions of package 3 go through as they are. A refused job needs no scan."""
        params = [dict(set=sets.DEV, index=i, controller="camera", conditions=["none", "firstbuild-high"], options=dict(feel=dict(beside=.015), look=True), planner=dict(cabinet=True, wide=True), hand="sprung") for i in range(3)]
        with tempfile.TemporaryDirectory() as d:
            path, runs = Path(d) / "x", self.runs()
            lines = [dict(status="done", job=i, params=p, commit="c", record=dict(runs=[r])) for i, (p, r) in enumerate(zip(params, (runs[0], runs[2], runs[1])))]
            path.write_text("".join(json.dumps(x) + "\n" for x in [*lines, dict(status="error", job=3, params=params[0], record=None)]))
            self.assertEqual(grazes.jobs(str(path), 40), [dict(tries=[params[0]]), dict(tries=[params[2]])])
            path.write_text(json.dumps(dict(status="done", job=1, commit="c", params=dict(set="canister45"), record=dict(canister45=[]))) + "\n")
            with self.assertRaisesRegex(ValueError, "ran on canister45"):
                grazes.jobs(str(path), 40)

    def test_the_baseline_by_the_new_rule(self):
        """score/results: base03 is base02 with hits. Nothing in the columns delivered and strict, and two runs in the headline."""
        old, new = (json.loads((Path(table.__file__).parent / f"results/{n}.json").read_text()) for n in ("base02", "base03"))
        key = lambda r: (r["controller"], r["index"], r["condition"])
        a, b = ({key(r): r for r in z["runs"]} for z in (old, new))
        self.assertEqual((len(a), a.keys()), (1200, b.keys()))
        differ = lambda *names: {k for k in a if any(a[k][n] != b[k][n] for n in names)}
        self.assertEqual(differ("delivered", "strict", "executed", "refusal", "events", "final", "end_mm", "feel_N", "tip_N", "drop_mm", "interference", "end_s", "broke"), set())
        self.assertEqual(differ("delivered_with_touch"), {("known", 74, "firstbuild"), ("known", 149, "firstbuild")})
        self.assertEqual(differ("cause", "stage"), {("known", 74, "firstbuild"), ("known", 149, "firstbuild"), ("camera", 43, "firstbuild")})
        self.assertEqual((new["hits"]["runs"], new["hits"]["known"], new["hits"]["taken"]), (1048, 1048, 2))
        cell = next(z for z in new["table"] if (z["controller"], z["condition"], z["rooms"]) == ("known", "firstbuild", "all"))
        self.assertEqual([cell[k] for k in ("with_touch", "delivered", "strict", "n")], [70, 72, 59, 150])

    def test_a_job_tried_again_counts_once(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(batch(d, "a", self.runs()[:1]))
            good = dict(json.loads(path.read_text()), job=7)
            path.write_text("".join(json.dumps(x) + "\n" for x in (dict(good, status="error", record=None), good)))
            runs, bad = table.load([str(path)])
        self.assertEqual((len(runs), len(bad), runs[0]["delivered_with_touch"]), (1, 0, True))

    def test_second_attempts_and_long_names_are_shown(self):
        runs = self.runs()
        for r, (n, s) in zip(runs, ((2, 12.5), (2, 9.), (1, 0.), (1, 3.))):
            r["metrics"].update(attempts=n, extra_s=s)
            r["options"] = dict(feel=dict(source="axial", gap=.0006), retry=True)
        with tempfile.TemporaryDirectory() as d:
            text = table.text(table.summary(runs := table.load([batch(d, "a", runs)], ["study"])[0]), runs, [])
        line = next(x for x in text.splitlines() if x.startswith("STUDY known") and " all " in x)
        self.assertTrue(line.startswith('STUDY known feel={"source": "axial", "gap": 0.0006} retry=true  none'), line)
        self.assertRegex(line, r"2/4 .* 2, 1 +6\.0 12\.5 ")

    def test_a_study_is_in_no_headline(self):
        """By its own word, or by an option that is put aside, as in every batch from before the rule."""
        plain, said, old = self.runs(), self.runs(), self.runs()
        for r in said:
            r["request"]["study"] = True
        for r in old:
            r["options"] = dict(eye=True)
        self.assertEqual([[verdict.study(r) for r in rs] for rs in (plain, said, old)], [[False] * 4, [True] * 4, [True] * 4])
        with tempfile.TemporaryDirectory() as d:
            paths = [batch(d, n, rs) for n, rs in (("a", plain), ("b", said), ("c", old))]
            for path in paths[1:]:
                with self.assertRaisesRegex(ValueError, "4 of 4 runs are odd in study. Say --allow study"):
                    table.load([path])
                with self.assertRaisesRegex(ValueError, "--allow study"):
                    compare.runs_of(path)
            file = Path(d) / "out.json"
            shown = {}
            for name, args in (("alone", [paths[0]]), ("beside", [*paths, "--allow", "study"])):
                with contextlib.redirect_stdout(io.StringIO()) as out, patch.object(sys, "argv", ["table", *args, "--out", str(file)]):
                    table.main()
                shown[name] = out.getvalue(), json.loads(file.read_text())
        text, both = shown["beside"][0], shown["beside"][1]
        self.assertTrue(text.startswith(shown["alone"][0].rstrip("\n")))    # not a letter of the other table changes
        self.assertEqual({k: v for k, v in both.items() if k not in ("batches", "runs", "studies")}, {k: v for k, v in shown["alone"][1].items() if k not in ("batches", "runs")})
        self.assertIn("STUDY RUNS, NO SCORES", text[len(shown["alone"][0]):])
        self.assertEqual({z["controller"] for z in both["studies"]["table"]}, {"STUDY known", "STUDY known eye=true"})

    def test_a_scored_job_has_no_option_that_is_put_aside(self):
        job = dict(set=sets.DEV, index=0, controller="known", conditions=["none"])
        for options in (dict(retry=True), dict(feel=True, look=dict(patience=1.)), dict(eye=True)):
            with self.assertRaisesRegex(ValueError, "No scored run has the option"):
                run.one(dict(job, options=options))
            run.scored(dict(job, options=options, study=True))
        with self.assertRaisesRegex(ValueError, "true or false"):
            run.scored(dict(job, options=dict(eye=True), study="no"))
        run.scored(dict(job, options=dict(retry=False, look=None, feel=True)))

    def test_what_a_switch_assumes_stands_beside_its_numbers(self):
        """In the table, in its file and in a comparison, once per switch and only where a run has it."""
        words = controllers.ASSUMES["tops"]
        for said in ("level", "steps up", "Thin objects", "not seen"):
            self.assertIn(said, words)
        for planner, there in ((dict(tops=True, board=True), True), (dict(tops="strip"), False), (dict(tops=False, cabinet=True), False), (None, False)):
            rs = self.runs()
            for r in rs:
                r["options"] = dict(feel=True, **({"planner": planner} if planner else {}))
            with tempfile.TemporaryDirectory() as d:
                file = Path(d) / "out.json"
                with contextlib.redirect_stdout(io.StringIO()) as out, patch.object(sys, "argv", ["table", batch(d, "a", rs), "--out", str(file)]):
                    table.main()
                self.assertEqual(json.loads(file.read_text())["assumes"], [words] * there)
            self.assertEqual(out.getvalue().splitlines().count("ASSUMED: " + words), int(there), planner)

    def test_where_the_worktop_ends_is_assumed_by_the_camera_alone(self):
        """edge feels for ends that the camera's room has from the simulated kitchens. An old record without the sentence gets it in the table as well, known never, and without edge not a letter of
        the table changes."""
        words = controllers.ASSUMES["edge"]
        for said in ("0.66 m", "draining board", "known measures of the simulated kitchens", "not from the picture", "error of the arm"):
            self.assertIn(said, words)
        shown = {}
        for who in ("known", "camera"):
            for name, planner in (("edge", dict(ample=True, edge=True)), ("off", dict(ample=True, edge=False)), ("tops", dict(tops=True))):
                rs = self.runs()
                for r in rs:
                    r["controller"], r["options"] = who, dict(planner=planner)
                    self.assertNotIn("seen", r["metrics"])
                with tempfile.TemporaryDirectory() as d:
                    file = Path(d) / "out.json"
                    with contextlib.redirect_stdout(io.StringIO()) as out, patch.object(sys, "argv", ["table", batch(d, "a", rs), "--out", str(file)]):
                        table.main()
                    lines = [x for x in out.getvalue().splitlines() if "ASSUMED" in x]
                    shown[who, name] = lines, json.loads(file.read_text())["assumes"]
        self.assertEqual(shown, {(who, name): ([f"ASSUMED: {x}" for x in xs], xs) for who in ("known", "camera") for name, xs in (("edge", [words] * (who == "camera")), ("off", []), ("tops", [controllers.ASSUMES["tops"]]))})
        self.assertEqual(controllers.assumes({}, "camera") + controllers.assumes(dict(planner=None, feel=True), "camera") + controllers.assumes(dict(planner=dict(tops="strip")), "camera"), [])

    def test_requests_out_of_reach_are_named_and_still_counted(self):
        rs = self.runs()
        for r in rs:
            r["request"]["set"] = sets.DEV
        rs[2]["request"].update(index=24)
        with tempfile.TemporaryDirectory() as d:
            runs, bad = table.load([batch(d, "a", rs)])
        z = table.beyond(runs)
        self.assertEqual((z["requests"], z["of"], z["runs"], z["delivered"]), ([24], 4, 1, int(rs[2]["delivered_with_touch"])))
        self.assertIn("1 of the 4 requests ask for what no pose of this body was found to reach: 24 ", table.text(table.summary(runs), runs, bad))
        self.assertEqual(sum(x["n"] for x in table.summary(runs) if x["rooms"] == "all"), 4)
        self.assertIsNone(table.beyond([r for r in runs if r["request"]["index"] != 24]))
        self.assertIsNone(table.beyond([dict(r, body="xlerobot") for r in runs]))

    def test_regression_check(self):
        old = {str(i): table.compact(dict(r, commit="x")) for i, r in enumerate(self.runs())}
        self.assertEqual(regress.compare(old, copy.deepcopy(old)), (4, []))
        new = copy.deepcopy(old)
        new["0"].update(delivered=False, cause="gripping")
        del new["3"]
        same, changed = regress.compare(old, new)
        self.assertEqual((same, len(changed)), (3, 2))
        self.assertIn("delivered True -> False, cause none -> gripping", changed[0])
        self.assertEqual(len(regress.jobs()), 30)

    def test_regression_check_names_what_the_new_rule_changed(self):
        with tempfile.TemporaryDirectory() as d:
            old, plain = self.runs(), self.runs()
            new = self.hit(self.runs(), 0)
            verdict.judge(new[3]).update(cause="carrying")                  # something else has changed as well
            for r in (*old, *new, *plain):
                r["hashes"]["final"] = "f"
            name = batch(d, "new", new)
            rows = {k: {n: v for n, v in r.items() if n not in ("hits", "hit_N", "first_hit")} for k, r in regress.rows(batch(d, "old", old))[0].items()}
            reference = Path(d) / "reference.json"
            reference.write_text(json.dumps(dict(commit="c" * 40, with_touch=dict(none=2, firstbuild=0), runs=rows)))
            out = io.StringIO()
            with patch.object(regress, "REFERENCE", reference), patch("sys.argv", ["regress", "check", name]), contextlib.redirect_stdout(out), self.assertRaises(SystemExit) as end:
                regress.main()
            self.assertEqual(end.exception.code, 1)
            self.assertIn("same final state in 4 of 4 runs; 2 verdicts changed, 1 of them because hard hits count now", out.getvalue())
            self.assertRegex(out.getvalue(), r"0 none mug same: .*  \(hard hits count now\)")
            with contextlib.redirect_stdout(io.StringIO()) as out:
                self.assertEqual(regress.equal(name, batch(d, "same", new)), 0)
                self.assertEqual(regress.equal(name, batch(d, "plain", plain)), 1)
            self.assertIn("4 of 4 runs", out.getvalue())
            self.assertIn("2 of 4 runs", out.getvalue())


if __name__ == "__main__":
    unittest.main()
