"""Load cells that break (control/cells.py): found after the same time at every cycle, never on a sound cell, and the hand comes off. Made-up readings, no physics."""
import copy
from dataclasses import replace
import unittest

import numpy as np

import control
from control import cells
from rig import api
from tests.test_control import spoon
from tests.test_gentle import Support, cup

CYCLES = .005, .01, .027, .04


def told(cycle, wrong=lambda t, f, rng: f, until=6., feels=False, s=cells.Settings()):
    """A cell that is read at this cycle and gives a new value every 10 ms, 0.1 N of noise, as the simulated one, on a force that swings by 3 N. -> (s, what the rule says) or None"""
    cell, rng, t, value, at = cells.Cell(s), np.random.default_rng(5), 0., None, -1.
    while t < until:
        if t >= at + .01 - 1e-9:
            at, value = t, -8. + 3. * np.sin(4. * t) + .1 * rng.normal()
            value = wrong(t, value, rng)
        said = cell(t, value, feels)
        if said:
            return t, said
        t += cycle
    return None


class Rules(unittest.TestCase):
    def test_a_sound_cell_is_left_alone(self):
        for cycle in CYCLES:
            for feels in (False, True):
                self.assertIsNone(told(cycle, feels=feels), (cycle, feels))

    def test_each_fault_is_found_after_seconds_and_not_after_readings(self):
        faults = dict(dead=(lambda t, f, rng: 0. if t >= 2. else f, .06, "is dead, it says 0 N all the time"),
                      stuck=(lambda t, f, rng: -7.25 if t >= 2. else f, .06, "is stuck, it has said -7.25 N and nothing else"),
                      gone=(lambda t, f, rng: None if t >= 2. else f, .1, "gives no value"),
                      nan=(lambda t, f, rng: float("nan") if t >= 2. else f, .1, "gives no value"),
                      noisy=(lambda t, f, rng: f + 2. * rng.normal() if t >= 2. else f, .2, "is too noisy, it jumps by"))
        for name, (wrong, soon, text) in faults.items():
            for cycle in CYCLES:
                t, said = told(cycle, wrong)
                self.assertIn(text, said, (name, cycle))
                late = max(soon, 16 * max(cycle, .01)) if name == "noisy" else soon          # a slow robot has fewer values to judge from
                self.assertTrue(2. < t <= 2. + late + 2 * cycle + 1e-9, (name, cycle, t))

    def test_one_blow_is_no_noise(self):
        self.assertIsNone(told(.005, lambda t, f, rng: f + 60. * (2. <= t < 2.03)))
        self.assertIsNone(told(.005, lambda t, f, rng: f + 25. * max(0., min(1., (t - 2.) / .08))))

    def test_a_touch_goes_on_rising_and_is_gone_when_the_hand_has_risen(self):
        def descent(after, cycle):
            rng, touch = np.random.default_rng(2), cells.Touch(cells.Settings(), 0.)
            for n in range(round(2.8 / cycle)):
                t = n * cycle
                f = -8. + .1 * rng.normal() + (1. if 1.99 <= t <= 2. else after(t - 2.) if t > 2. else 0.)
                said = touch(t, f, t <= 2.)
                if said:
                    return said
        for cycle in (.005, .01):
            self.assertIsNone(descent(lambda x: max(0., 4. - 40. * abs(x - .05)), cycle))
            self.assertRegex(descent(lambda x: 0., cycle), r"never rose above [01]\.\d N$")
            self.assertIn("+7.9 N are left", descent(lambda x: 8., cycle).replace("+8.0", "+7.9").replace("+8.1", "+7.9"))
            # Known block 50: the hand is raised by 14 mm in 0.13 s after the touch, and its own mass pulls. That stopped 5 of 214 good runs while the mean of 0.25 to 0.35 s was judged
            swing = lambda x: max(0., 4. - 40. * abs(x - .05)) + (-1.5 if .22 <= x < .28 else 2. if .29 <= x < .39 else 0.)
            self.assertIsNone(descent(swing, cycle))

    def test_a_touch_is_also_judged_when_the_next_descent_comes_early(self):
        for left in (0., 3.):
            touch = cells.Touch(cells.Settings(), 0.)
            for n in range(500):
                self.assertIsNone(touch(.005 * n, -8. + (1. if n == 400 else 4. if 400 < n < 410 else left if n >= 410 else 0.), n <= 400))
            (self.assertIn if left else self.assertNotIn)("+3.0 N are left", touch.rest() or "")
            self.assertIsNone(touch.rest())                     # once only


class SetDown(unittest.TestCase):
    """A cup on a support that is a spring, with the gentle set-down."""

    @classmethod
    def setUpClass(cls):
        cls.prog = cup(land=1.8)

    def play(self, cell=lambda f: f, low=0., on=True, **settings):
        world = Support(self.prog, low, cell)
        ctl = control.make(copy.deepcopy(self.prog), world.robot.spec, world.robot.kin, gentle=True, cells=(settings or True) if on else None)
        said, stop = [], None
        step = ctl.step

        def kept(r):
            c = step(r)
            said.append(c)
            return c
        ctl.step = kept
        if on:                                      # Support sets the clock of the program itself
            ctl.__class__ = type("Clocked", (type(ctl),), dict(k=property(lambda self: self.ctl.k, lambda self, k: setattr(self.ctl, "k", k)), prog=property(lambda self: self.ctl.prog)))
        try:
            world.play(ctl, "Enter")
        except api.Stopped as x:
            stop = x
        return world, ctl, [c for c in said if c is not None], stop

    def test_a_sound_cell_changes_no_command(self):
        (_, ctl, a, stop), (_, _, b, _) = self.play(), self.play(on=False)
        self.assertIsNone(stop)
        self.assertEqual(len(a), len(b))
        for x, y in zip(a, b):
            self.assertEqual((x.t, x.phase, x.jaw, x.base), (y.t, y.phase, y.jaw, y.base))
            for k in "ab":
                np.testing.assert_array_equal(x.q[k], y.q[k])
        note = ctl.log["cells"]
        self.assertEqual((note["on"], list(note["until"].values()), "stopped" in note, note["touches"]), (True, ["Land"], False, []))
        self.assertLess(max(note["jumps_N"][k]["rough"] for k in note["until"]), .6)

    def broken(self, name, at, value):
        """The cell says ``value``(what it should say) from the middle of this phase on."""
        s = next(x for x in self.prog.segments if x.name == name)
        begin = next(x for x in self.prog.segments if x.name == "Enter").t0
        seen = [0]

        def cell(f):
            seen[0] += 1
            return value(f) if .005 * seen[0] + begin > s.t0 + at * (s.t1 - s.t0) else f
        return self.play(cell)

    def test_it_stops_wherever_the_cell_breaks_before_the_set_down_is_over(self):
        rng = np.random.default_rng(4)
        for name in ("Lift", "Transfer", "Place", "Land"):
            for value, text in ((lambda f: 0., "is dead"), (lambda f: -9.5, "is stuck"), (lambda f: None, "gives no value"), (lambda f: f + 2. * rng.normal(), "is too noisy")):
                world, ctl, said, stop = self.broken(name, .3, value)
                self.assertIsNotNone(stop, (name, text))
                self.assertEqual(stop.reason, "internal")
                self.assertIn(text, stop.detail)
                self.assertRegex(stop.detail, "the hand sets down by it$")
                self.assertLess(world.peak, 12., (name, text))
                self.assertTrue(all(g.force_N for g in [said[-1].jaw[world.tag]]))          # it keeps what it holds
                self.assertFalse(any(c.phase[:1] == "+" for c in said))                     # the scorer's clock never waits after the grip

    def test_out_of_the_grip_it_goes_back_the_way_it_came(self):
        """Straight out along the hand is another way: it ended in a wall cabinet with 145 to 150 N, 8 of 8 (known block 20)."""
        for name, far in (("Enter", .02), ("Grip", .02)):
            _, ctl, said, stop = self.broken(name, .7, lambda f: 0.)
            self.assertIn("is dead", stop.detail)
            at = next(i for i, c in enumerate(said) if c.t >= ctl.log["cells"]["t"] - 1e-9)
            went, back = [np.r_[c.q["a"], c.q["b"]] for c in said[:at] if c.phase in ("Enter", "Grip")], [np.r_[c.q["a"], c.q["b"]] for c in said[at:]]
            for q in back:
                self.assertLess(min(np.abs(q - x).max() for x in went), 2e-3)               # between two commands that it had sent before
            k = next(iter(ctl.until))
            place = lambda c: ctl.kin[k].fk(c.q[k])[0]
            self.assertAlmostEqual(float(np.linalg.norm(place(said[-1]) - place(said[at - 1]))), far, delta=2e-3)
            self.assertTrue(all(g.force_N is None and g.open_m >= self.prog.gap for g in said[-1].jaw.values() if g is said[-1].jaw[k]))

    def test_a_feeling_hand_goes_up_to_where_the_descent_began(self):
        world = Support(self.prog, 0.)
        for deep, up in ((.008, .008), (.0015, .003)):
            ctl = control.make(copy.deepcopy(self.prog), world.robot.spec, world.robot.kin, gentle=True, cells=True)
            k, q = world.tag, {k: np.array(q) for k, q in world.first.q.items()}
            for n in range(100):
                c = api.Command(t=.005 * n, q={**q, k: q[k] - np.eye(6)[0] * deep * n / 99}, jaw=dict.fromkeys("ab", api.Grip(.05)), phase="+feel")
                ctl.remember(c.t, c)
                ctl.last = c
            ctl.goals.append((c.t, {}))
            out = []
            with self.assertRaises(api.Stopped):
                for x in ctl.leave("made up"):
                    out.append(x)
            self.assertAlmostEqual(float(out[-1].q[k][0] - c.q[k][0]), up, places=6)
            np.testing.assert_array_equal(out[-1].q["b" if k == "a" else "a"], q["b" if k == "a" else "a"])
            self.assertEqual({x.phase for x in out}, {"+Back off"})
            self.assertLessEqual(max(np.diff([x.q[k][0] for x in out])), .02 * .005 + 1e-9)

    def test_after_the_set_down_nobody_needs_it(self):
        for value in (lambda f: 0., lambda f: None):
            _, ctl, _, stop = self.broken("Release", .1, value)
            self.assertIsNone(stop)
            self.assertIn("unused", ctl.log["cells"])

    def test_a_poor_tare_ends_the_run_before_the_hand_goes_down(self):
        """Camera, mug 1, none: a tare that scattered by 0.7 N, and the mug was pressed on the table with 278 N for 4 s."""
        count, carry = iter(range(10 ** 6)), next(x for x in self.prog.segments if x.name == "Transfer")
        world, _, said, stop = self.broken("Transfer", 1. - .25 / (carry.t1 - carry.t0), lambda f: f + 1.2 * np.sin(.3 * next(count)))         # it swings, and no value jumps
        self.assertIn("can't set down by its load cell: noise", stop.detail)
        self.assertEqual(world.peak, 0.)

    def test_a_lift_that_stays_up_is_a_press_whatever_the_cell_says(self):
        world = Support(self.prog, 0.)
        for cycle in CYCLES:
            ctl = control.make(copy.deepcopy(self.prog), world.robot.spec, world.robot.kin, gentle=True, cells=True)
            k, q = world.tag, {k: np.array(q) for k, q in world.first.q.items()}
            ctl.last = api.Command(t=0., q=q, jaw=dict.fromkeys("ab", api.Grip(.05, 7.)), phase="Place")
            for up, late in ((.0015, None), (.0025, .1)):
                ctl.goals.clear()
                ctl.behind, at = {}, None
                for n in range(round(1. / cycle)):
                    t = n * cycle
                    ctl.goals.append((t, {k: float(q[k][0]) for k in ctl.sets}))
                    said = ctl.presses(replace(world.first, t=t, age=.02, q={**q, k: q[k] + np.eye(6)[0] * up * (t >= .5)}), "Place")
                    if said:
                        at = t
                        break
                if late is None:
                    self.assertIsNone(at)
                else:
                    self.assertTrue(.5 + late - 1e-9 <= at <= .5 + late + 2 * cycle, (cycle, at))
                    self.assertEqual(said, (k, f"hand {k} presses: its lift stays 2.5 mm above its goal, whatever the load cell says"))


class Words(unittest.TestCase):
    def test_the_reason_names_what_goes_by_the_cell_now(self):
        """A spoon: the hand comes down by its cell, feels for the table just before the grip, gives way in it and sets down."""
        _, prog = spoon()
        robot = Support(prog, 0.).robot
        ctl = control.make(copy.deepcopy(prog), robot.spec, robot.kin, feel=True, gentle=True, cells=True)
        names, (k,) = [x.name for x in ctl.ctl.prog.segments], ctl.until
        for phase, first, text in (("Reach", "Reach", "it tells when the hand runs into something"), ("Enter", "+feel", cells.FEELING), ("Enter", "+Back", cells.FEELING),
                                   ("Grip", "Grip", "the hand gives way by it while the jaws close"), ("Lift", "Lift", "the hand sets down by it")):
            self.assertEqual(ctl.what(k, names.index(phase), first), text, phase)
        self.assertEqual(ctl.log["cells"]["until"], {k: "Place"})


class Making(unittest.TestCase):
    def test_a_robot_without_cells_is_left_alone(self):
        prog = cup(land=1.8)
        world = Support(prog, 0.)
        ctl = control.make(copy.deepcopy(prog), replace(world.robot.spec, wrist_force=False), world.robot.kin, gentle=True, cells=True)
        self.assertEqual((ctl.log["cells"]["on"], ctl.log["cells"]["why"]), (False, "this robot has no load cells"))

    def test_the_guard_stays_outside(self):
        prog = cup(land=1.8)
        world = Support(prog, 0.)
        ctl = control.make(copy.deepcopy(prog), world.robot.spec, world.robot.kin, gentle=True, cells=True, guard=dict(watch=True))
        self.assertEqual([type(x).__name__ for x in (ctl, ctl.ctl, ctl.ctl.ctl)], ["Guarded", "Checked", "Controller"])
        self.assertLessEqual({"gentle", "cells", "guard"}, set(ctl.log))


if __name__ == "__main__":
    unittest.main()
