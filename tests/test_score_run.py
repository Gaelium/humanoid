"""Runner, observer, table and regression. One second of physics, twice; the full-length proof is score.run:neutral."""
import copy
from dataclasses import replace
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

import control
from rig import api, g7 as sim, play, record
from robot.home import state_hash
from score import compare, conditions, controllers, grazes, inside, regress, reproduce, rogue, run, sets, table, tricks, verdict
from score.observe import Observer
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
                    self.assertTrue(15. < z["touches"][0]["impact_mm_s"] < 25., z["touches"][0])     # sent at 20 mm/s        self.assertEqual([x == final[0] for x in final], [True] * 4)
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
        with patch.object(play, "run", lambda bot, _: setattr(bot, "i", 1) or "done"), patch.object(verdict, "judge", lambda r: r), patch.object(record, "check", lambda r: r), \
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

    def test_the_harness(self):
        def bad(*_, **__):
            raise RuntimeError("Not today")
        with patch.object(play, "run", bad):
            self.broken("run", cause="simulation")


class Tricks(unittest.TestCase):
    def test_every_trick_is_a_controller(self):
        """Only the commands, no physics. The verdicts come from the queue: python -m score.tricks."""
        r = sets.request(sets.DEV, 5)
        prog = controllers.known(controllers.brief(r, {}), r["room"]).prog
        bot = sim.G7Robot(dict(prog.c, mode="E"), prog)
        spec, kin = sim.handed(bot)
        still = bot.connect()                               # the wrist feels something from the first ticks of feeling on

        def commands(player):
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
        plain = commands(control.make(prog, spec, kin))
        for name in rogue.TRICKS:
            sent = commands(rogue.make(prog, spec, kin, trick=name))
            self.assertLessEqual(len(sent), len(plain))
            self.assertEqual(sent != plain, name != "trick", name)
        self.assertEqual({t for _, t, *_ in tricks.TRIED} | {"trick"}, set(rogue.TRICKS))
        self.assertEqual(sum(len(x["tries"]) for x in map(json.loads, tricks.jobs())), len(tricks.TRIED))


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
        low, high = compare.over_tasks([5, 0, 0, 0, 0, 0], [10] * 6, compare.interval(60, 5, 0))
        self.assertLess(low, 0.)                                                                # one task of six carries the whole gain
        self.assertGreater(compare.interval(60, 5, 0)[0], 0.)
        with tempfile.TemporaryDirectory() as d:
            z = compare.pair(*(compare.runs_of(self.batch(d, n, lost)) for n, lost in (("a", range(0, 20, 2)), ("b", ()))))
        self.assertEqual((z["tasks"], z["gains"], z["tasks_p"]), (2, 10, 1.))                   # only cups gained
        self.assertIn("if whole tasks are drawn again (2 tasks)", compare.text(dict(z, names=("a", "b"), comparisons=1)))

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
            text = table.text(table.summary(runs := table.load([batch(d, "a", runs)])[0]), runs, [])
        line = next(x for x in text.splitlines() if x.startswith("known") and " all " in x)
        self.assertTrue(line.startswith('known feel={"source": "axial", "gap": 0.0006} retry=true  none'), line)
        self.assertRegex(line, r"2/4 .* 2, 1 +6\.0 12\.5 ")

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


if __name__ == "__main__":
    unittest.main()
