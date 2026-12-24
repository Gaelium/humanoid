"""Setting down gently (control/gentle.py) and the safety net of the feeling descent (control/feel.py), without physics: the support is a spring under the command."""
import copy
from dataclasses import replace
import unittest

import numpy as np

import control
from control import feel, gentle
from plant import attempts
from rig import api
from score import controllers, sets
from tests.test_control import Bench, Fake, spoon

STIFF = 22e3                    # N/m, the arm of the simulated robot


def cup(**planner):
    case = sets.request("dev150", 0)
    prog = controllers.known(controllers.brief(case, {}), case["room"], **planner).prog
    prog.c = dict(prog.c, mode="E")
    return prog


class Support:
    """Readings 25 ms late from an arm whose hand can't sink below ``low`` (m under the planned end of "Place"). ``cell`` changes what the load cell says."""

    def __init__(self, prog, low, cell=lambda f: f):
        self.robot = attempts.Robot(prog.c, prog)
        self.first, self.low, self.cell, self.peak, self.late = self.robot.connect(), low, cell, 0., []
        self.rng = np.random.default_rng(3)
        self.tag = next(s.grip for s in prog.segments if s.name == "Grip")
        end = next(s.q1 for s in prog.segments if s.name == "Place")
        self.kin = self.robot.kin[self.tag]
        self.floor = self.kin.fk(end["ab".index(self.tag)])[0][2] - low

    def play(self, ctl, begin="Lift"):
        ctl.k = round(next(s.t0 for s in ctl.prog.segments if s.name == begin) / .005)
        r, said = self.first, []
        while (c := ctl.step(r)) is not None:
            said.append(c)
            q, held, down = np.asarray(c.q[self.tag]), c.phase in ("Transfer", "Place", "Land"), c.phase in ("Place", "Land", "Release")
            z = self.kin.fk(q)[0][2]
            sunk = max(0., self.floor - z) if down else 0.
            self.peak = max(self.peak, STIFF * sunk)
            if sunk:
                q = self.kin.nudge(q, (0., 0., sunk))[0]
            force = -10. - 2. * (held and not sunk) + STIFF * sunk + .15 * self.rng.normal()
            self.late = [*self.late[-5:], (r.t, {**c.q, self.tag: q}, {**self.first.wrist_N, self.tag: self.cell(force)})]
            _, q, f = self.late[0]
            r = replace(r, t=r.t + .005, fresh=True, q=q, wrist_N=f)
        return said


class Landing(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.plain, cls.slow = cup(), cup(land=1.8)

    def run_on(self, low, cell=lambda f: f, options=True):
        world = Support(self.slow, low, cell)
        ctl = control.make(copy.deepcopy(self.slow), world.robot.spec, world.robot.kin, gentle=options)
        return world, ctl, world.play(ctl)

    def test_the_pause_moves_what_follows_and_nothing_else(self):
        a, b = self.plain, self.slow
        self.assertEqual([s.name for s in b.segments if s.name != "Land"], [s.name for s in a.segments])
        for s in a.segments:
            t = next(x for x in b.segments if x.name == s.name)
            late = 1.8 if s.t0 >= next(x for x in a.segments if x.name == "Release").t0 - 1e-9 else 0.
            self.assertAlmostEqual(t.t0, s.t0 + late, places=4)
            np.testing.assert_array_equal(t.q1, s.q1)
        self.assertAlmostEqual(b.duration, a.duration + 1.8, places=4)

    def test_it_stops_where_the_support_is(self):
        for low in (-.0008, 0., .0008):             # the article hangs lower or higher in the hand than planned
            world, ctl, _ = self.run_on(low)
            felt = ctl.log["gentle"]["felt_mm"]
            self.assertLess(world.peak, 10., (low, felt))
            self.assertLess(abs(felt[world.tag] + 1e3 * low), .4, (low, felt))

    def test_a_broken_cell_is_named_and_does_not_press(self):
        for cell, why in ((lambda f: 0., "does not move"), (lambda f: None, "nothing to read"), (lambda f: float("nan"), "nothing to read"),
                          (lambda f, r=np.random.default_rng(0): f + 3. * r.normal(), "noise")):
            world, ctl, _ = self.run_on(-.0005, cell)
            self.assertIn(why, ctl.log["gentle"]["bad"][world.tag])
            self.assertLess(world.peak, 10., why)

    def test_a_cell_that_dies_on_the_way_down_is_not_taken_for_the_support(self):
        for low in (-.0005, .0005):
            died = []

            def cell(f):                            # reads 0 from 25 mm above the support on: that looks like a push of 12 N
                died.append(1)
                return 0. if len(died) > 940 else f
            world, ctl, _ = self.run_on(low, cell)
            felt = ctl.log["gentle"]["felt_mm"]
            self.assertIn("does not move", ctl.log["gentle"]["bad"][world.tag])
            self.assertLess(world.peak, 10.)
            self.assertLess(abs(felt[world.tag] + 1e3 * low), .6, (low, felt))

    def test_off_by_default(self):
        world = Support(self.plain, 0.)
        a = world.play(control.make(copy.deepcopy(self.plain), world.robot.spec, world.robot.kin, centre=True))
        b = Support(self.plain, 0.).play(control.make(copy.deepcopy(self.plain), world.robot.spec, world.robot.kin))
        self.assertEqual(len(a), len(b))
        self.assertTrue(all(np.array_equal(x.q[k], y.q[k]) for x, y in zip(a, b) for k in x.q))


class Rim(unittest.TestCase):
    def test_a_hand_on_the_rim_opens_goes_in_and_closes_again(self):
        case = sets.request("dev150", 18)
        prog = controllers.known(controllers.brief(case, {}), case["room"]).prog
        robot = attempts.Robot(dict(prog.c, mode="E"), prog)
        for push in (6., 1.2):                      # on the rim, and one finger on the inside of the wall
            ctl = control.make(copy.deepcopy(prog), robot.spec, robot.kin, gentle=True)
            enter, grip = (next(s for s in ctl.prog.segments if s.name == n) for n in ("Enter", "Grip"))
            ctl.k = round((enter.t1 - .3) / .005)
            r, jaw, trims, asked, late = robot.connect(), .052, [], [], [False] * 8
            while ctl.k < round(grip.t1 / .005) - 1:
                c = ctl.step(r)
                asked.append(c.jaw["a"])
                goal = c.jaw["a"].open_m if c.jaw["a"].force_N is None else .016
                jaw += float(np.clip(goal - jaw, -.030, .030)) * .1 if abs(goal - jaw) < .0015 else np.sign(goal - jaw) * .030 * .005
                late.append(c.phase == "Grip" and jaw < .032 and np.linalg.norm(ctl.trim["a"][:2]) < .005)
                on = late.pop(0)                    # the readings come 40 ms late
                noise = .1 * np.sin(1e3 * ctl.k)
                r = replace(r, t=r.t + .005, fresh=True, q=c.q, jaw={"a": jaw, "b": .016}, wrist_N={"a": -9. + push * on + noise, "b": -9. + noise})
                trims.append(ctl.trim["a"].copy())
            a, b = (robot.kin[k].fk(ctl.plain.q[k])[0] for k in "ab")
            moved = float(trims[-1][:2] @ (b - a)[:2]) / np.linalg.norm((b - a)[:2])
            steps = ctl.log["gentle"]["aside_mm"].get("a", [])
            if push < 2.:
                self.assertEqual((steps, moved), ([], 0.))
                continue
            self.assertEqual(len(steps), 1)
            self.assertAlmostEqual(1e3 * np.linalg.norm(trims[-1][:2]), steps[0], places=1)
            self.assertGreater(moved, .005)
            self.assertLessEqual(np.abs(np.diff(trims, axis=0)[:, :2]).max(), .020 * .005 + 1e-9)       # no jump
            opened = [n for n, g in enumerate(asked) if g.force_N is None and n > 80]
            self.assertTrue(opened and asked[-1].force_N is not None)
            self.assertLessEqual(ctl.trim["a"][2], gentle.Settings().rise + 1e-9)


class Net(unittest.TestCase):
    """The descent of the spoon hand onto a table that the reading does not show."""

    def descend(self, cell, **settings):
        _, prog = spoon()
        robot = attempts.Robot(prog.c, prog)
        s = feel.Settings(net=True, **settings)
        q = np.array(prog.at(next(x.t0 for x in prog.segments if x.name == "Grip"))[1][0])

        class World:
            kin, spec = robot.kin, robot.spec
        ctl, log = Fake(World, q), {}
        first, floor = robot.connect(), ctl.height("a", q) - .001
        steps, peak, late, rng = feel.touch(ctl, "a", s, s.hover, -s.depth, log), 0., [], np.random.default_rng(1)
        try:
            goal = next(steps)
            for i in range(6000):
                z = ctl.height("a", goal)
                sunk = max(0., floor - z)
                peak = max(peak, STIFF * sunk)
                here = robot.kin["a"].nudge(goal, (0., 0., sunk))[0] if sunk else goal
                late = [*late[-8:], (here, cell(-10. + STIFF * sunk + .15 * rng.normal(), i, rng))]
                ctl.reading = replace(first, t=.005 * i, fresh=True, q={**first.q, "a": late[0][0]}, wrist_N={"a": late[0][1], "b": 0.})
                goal = next(steps)
        except StopIteration as stop:
            return stop.value, None, peak, log
        except api.Stopped as stop:
            return None, stop, peak, log

    def test_a_good_cell_feels_as_before(self):
        found, stop, peak, log = self.descend(lambda f, i, r: f)
        self.assertIsNone(stop)
        self.assertLess(abs(found + .001), 3e-4)
        self.assertLess(peak, 10.)
        self.assertLess(log["held_mm"], .2)

    def test_a_reading_that_cannot_be_believed_ends_the_run_without_a_press(self):
        for name, cell, why in (("dead", lambda f, i, r: 0., "does not move"), ("stuck", lambda f, i, r: -9.7 if i > 200 else f, "does not move"),
                                ("gone", lambda f, i, r: None, "no force reading"), ("poor", lambda f, i, r: f + 2. * r.normal(), "noise"),
                                ("weak", lambda f, i, r: -10. + .03 * (f + 10.) + .1 * r.normal(), "holds the arm up")):
            found, stop, peak, log = self.descend(cell)
            self.assertIsInstance(stop, api.Stopped, name)
            self.assertIn(why, log["refused"], name)
            self.assertLess(peak, 10., name)
            self.assertIsNone(found, name)


if __name__ == "__main__":
    unittest.main()
