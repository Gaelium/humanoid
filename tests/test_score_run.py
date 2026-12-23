"""Runner, observer, table and regression. One second of physics, twice; the full-length proof is score.run:neutral."""
import copy
import json
from pathlib import Path
import tempfile
import unittest

import mujoco as mj
import numpy as np

import control
from rig import g7 as sim
from robot.home import state_hash
from score import conditions, controllers, regress, run, sets, table, verdict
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

    def touch(self, *ticks):
        """Ticks of 5 ms: (number, phase, force of hand a or None, another forbidden contact)."""
        o, t = Observer(), 0.
        for n, phase, force, accident in ticks:
            for _ in range(n):
                o.contact(t, phase, {} if force is None else dict(a=force), dict(a="alpad"), accident, .005)
                t += .005
        return o.contacts()

    def test_which_touches_are_deliberate(self):
        feel = [(10, "+feel", None, False), (12, "+feel", 6., False)]
        z = self.touch(*feel, (10, "+feel back", 2., False), (50, "Grip", None, False))
        self.assertEqual((z["accident_s"], z["feel_N"], z["feel_s"], z["touch_count"]), (None, 6., .05, 1))
        t, = z["touches"]
        self.assertEqual((t["start"], t["end"], t["peak_N"], t["phase"], t["deliberate"]), (.05, .155, 6., "+feel", True))
        self.assertIsNone(self.touch(*feel, (55, "+back", 2., False), (50, "Grip", None, False))["accident_s"])    # 0.275 s after
        late = self.touch(*feel, (70, "+back", 2., False))                                      # still pressing 0.35 s after
        self.assertEqual((late["feel_N"], late["accident_s"] is None), (None, False))
        self.assertAlmostEqual(self.touch((10, "Enter", None, False), (12, "Enter", 1., False))["accident_s"], .045)  # brushed the table
        self.assertIsNotNone(self.touch((10, "Enter", 1., False), (10, "+feel", 1., False))["accident_s"])            # began too early
        self.assertIsNotNone(self.touch(*feel, (5, "+feel", 6., True))["accident_s"])           # another part touched as well
        self.assertIsNone(self.touch((3, "Enter", 90., False), (9, "Enter", None, False))["accident_s"])              # 15 ms
        chatter = [(2, "+feel", 5., False), (2, "+feel", None, False)] * 5
        self.assertEqual(self.touch(*chatter)["touch_count"], 1)
        o = Observer()
        o.closed = "a"                                                                          # feeling with a closed hand
        for i in range(6):
            o.contact(.005 * i, "+feel", dict(a=3.), dict(a="alpad"), False, .005)
        self.assertIsNotNone(o.contacts()["accident_s"])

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

    def test_a_touch_has_the_name_of_its_geom(self):
        r = sets.request(sets.DEV, 1)
        prog = controllers.known(controllers.brief(r, {}), r["room"]).prog
        bot, o = sim.G7Robot(dict(prog.c, mode="E"), prog), Observer()
        v, table = bot.v, bot.task.support
        s = bot.servo
        low = bot.kin["a"].nudge(v.qpos[s.q][:6], (0., 0., 0.))[0]
        low[4], low[1:4] = np.pi / 2, (.3, -.5, .2)                     # hand a points down over the worktop
        for z in np.arange(.9, .3, -.001):                              # and sinks until a fingertip meets it
            low[0] = z
            v.qpos[s.q[:6]] = low
            mj.mj_forward(bot.m, v)
            pairs = bot.mon.sample(0., .005, bot.task.allowed)
            if any(b in table and a in bot.mon.pad for a, b in pairs):
                break
        o(bot, 0., "Enter", "", pairs)
        t, = o.contacts()["touches"]
        met = {bot.m.geom(int(g)).name for pair in v.contact.geom if set(map(int, pair)) & table for g in pair} - {"surface"}
        self.assertIn(t["geom"], met)
        self.assertTrue(any(x[2:] in ("nose", "strip") for x in met), met)


class Start(unittest.TestCase):
    def robots(self, i, name, **kw):
        r = sets.request(sets.DEV, i)
        prog = controllers.known(controllers.brief(r, {}), r["room"]).prog
        e = conditions.Errors(conditions.CONDITIONS[name], 40 + i)
        world = e.world(r["room"])
        return prog, e, sim.G7Robot(dict(prog.c, mode="A", seed=6), prog, world=world, play=e.play, seed=7,
                                    build=conditions.builder(e, r["room"], world), **dict(dict(zero=e.zero), **kw))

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
        """Needs native/build.sh, except that without it the Python planner answers and the programs are equal anyway."""
        for i in (0, 1, 4, 5):                      # cup, mug, spoon, block
            r = sets.request(sets.DEV, i)
            case = controllers.brief(r, {})
            a, b = (controllers.known(case, copy.deepcopy(r["room"]), **o) for o in ({}, dict(fast=True)))
            self.assertEqual(run.sha(a.prog.recipe()), run.sha(b.prog.recipe()), r["task"])
            self.assertEqual(a.info["checks"], b.info["checks"])
            self.assertTrue(b.info["fast"].startswith(("c", "python: ")))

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


class Counting(unittest.TestCase):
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
            with self.assertRaises(ValueError):
                table.load([batch(d, "a", self.runs()), batch(d, "b", self.runs()[:1])])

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
