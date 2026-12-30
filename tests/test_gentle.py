"""Setting down gently (control/gentle.py) and the safety net of the feeling descent (control/feel.py), without physics: the support is a spring under the command."""
import copy
from dataclasses import replace
from pathlib import Path
import unittest
from unittest import mock

import numpy as np

import control
from control import core, edge, feel, gentle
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

    def test_it_finds_the_support_where_the_edge_said_that_the_table_is(self):
        """control/edge.py keeps its correction in the trim to the end of the run. The search for the support has to go down from there."""
        prog = self.slow
        for z in (.006, -.006, .010):
            world = Support(prog, -z)
            ctl = control.make(copy.deepcopy(prog), world.robot.spec, world.robot.kin, gentle=True)
            ctl.prog.notes["edge"] = dict(want="z", link=None, places=[], settings={})
            part = edge.Edge(ctl)
            part.goal = np.array([.004, -.003, z, 0.])
            part.fits = {k: part.fit(k) for k in ctl.arms}
            ctl.k = round(next(s.t0 for s in ctl.prog.segments if s.name == "Lift") / .005)
            part.now = {k: part.share(k) for k in ctl.arms}
            for k in ctl.arms:
                ctl.trim[k][:] = part.goal * part.now[k]
            ctl.parts.insert(0, part)
            world.play(ctl)
            self.assertEqual(part.now[world.tag][2], 1.)
            self.assertLess(world.peak, 10., z)
            self.assertLess(abs(ctl.log["gentle"]["felt_mm"][world.tag]), .5, z)         # as far from the end of "Place" as without any offset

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


class Wall(unittest.TestCase):
    """The prototypes of study 13 on a dish whose wall, 16 mm between the pads, is not where the hands expect it. No dish moves here and nothing is pressed."""
    @classmethod
    def setUpClass(cls):
        case = sets.request("dev150", 18)
        cls.prog = controllers.known(controllers.brief(case, {}), case["room"], pace=dict(bowl={"Grip": 1.3}, plate={"Grip": 1.3})).prog
        cls.robot = attempts.Robot(dict(cls.prog.c, mode="E"), cls.prog)

    def close(self, off, **options):
        """-> (controller, which finger came first, jaw openings, trims by hand) with the wall ``off`` m nearer to the middle of the dish than hand a believes, and as much farther out for hand b."""
        prog, robot = self.prog, self.robot
        ctl = control.make(copy.deepcopy(prog), robot.spec, robot.kin, gentle=options or True)
        enter, grip = (next(s for s in prog.segments if s.name == n) for n in ("Enter", "Grip"))
        ctl.k = round(enter.t0 / .005)
        r, jaw, first, gaps, trims, late = robot.connect(), dict.fromkeys("ab", prog.gap), {}, [], [], []
        while ctl.k < round(grip.t1 / .005) - 1:
            c = ctl.step(r)
            for k, side in (("a", off), ("b", -off)):
                n = robot.kin[k].fk(ctl.plain.q[k])[1][:, 1] * (1., 1., 0.)
                n *= np.sign(robot.kin[k].fk(ctl.plain.q[k])[1][2, 1]) / np.linalg.norm(n)
                left = side - float(ctl.trim[k][:3] @ n)
                goal = c.jaw[k].open_m if c.jaw[k].force_N is None else 0.
                jaw[k] = max(jaw[k] + float(np.clip(goal - jaw[k], -.00015, .00015)), .016 + 2. * abs(left))
                if c.phase == "Grip" and jaw[k] <= .0161 + 2. * abs(left):
                    first.setdefault(k, "outer" if left < 0. else "inner")
            late.append(dict(jaw))
            r = replace(r, t=r.t + .005, fresh=True, q=c.q, jaw=late[max(0, len(late) - 6)], wrist_N={k: -9. + .1 * np.sin(1e3 * ctl.k) for k in "ab"})
            gaps.append(dict(jaw))
            trims.append({k: v[:3].copy() for k, v in ctl.trim.items()})
        return ctl, first, gaps, trims

    def test_the_outer_finger_comes_first_and_both_arrive(self):
        for off in (-.006, 0., .006):
            ctl, first, gaps, trims = self.close(off, under=.008)
            self.assertEqual(first, dict(a="outer", b="outer"), off)
            self.assertLess(max(gaps[-1].values()), .0205, off)
            for k in "ab":
                self.assertLess(np.abs(np.diff([t[k] for t in trims], axis=0)).max(), 2.1e-4)      # no jump
        _, first, _, _ = self.close(.006)
        self.assertEqual(first, dict(a="inner", b="outer"))

    def test_the_second_hand_waits_for_the_first(self):
        ctl, _, gaps, _ = self.close(0., turns=1.4)
        a, b = (next(n for n, g in enumerate(gaps) if g[k] < .020) for k in ctl.arms)
        self.assertGreater(b - a, .3 / .005)
        self.assertLess(ctl.log["gentle"]["second_s"], 1.4 + .01)

    def test_deeper_only_as_far_as_the_table_allows(self):
        for floor in (0., .010, .100):
            ctl, _, _, trims = self.close(0., overlap=.005, floor=floor)
            for k in "ab":
                high, R = feel.clearance(ctl.prog, k, "Grip")
                sunk = -min(t[k][2] for t in trims)
                self.assertAlmostEqual(sunk, min(.005 * -R[2, 0], max(0., high - floor)), places=4)

    def test_off_by_default(self):
        ctl, _, _, _ = self.close(0.)
        self.assertFalse({"under_mm", "deep_mm", "second_s"} & set(ctl.log["gentle"]))

    def test_slanted_the_hands_come_from_twice_as_far_out(self):
        prog, robot = self.prog, self.robot
        ctl = control.make(copy.deepcopy(prog), robot.spec, robot.kin, feel=dict(slant=True))
        part = next(p for p in ctl.parts if isinstance(p, feel.Feel))
        enter = next(s for s in prog.segments if s.name == "Enter")
        ctl.reading, ctl.k = robot.connect(), round(enter.t0 / .005)
        ctl.plain = core.play.HookPlayer.step(ctl, ctl.reading)
        part.lean = {k: part.leaning(k, ctl.plain.q[k]) for k in ctl.arms}
        for k in ctl.arms:
            ctl.trim[k] += part.aside(k)
        way = {k: [] for k in ctl.arms}
        while ctl.k < round(enter.t1 / .005) - 1:
            u = (ctl.k * .005 - enter.t0) / (enter.t1 - enter.t0)
            ctl.plain = core.play.HookPlayer.step(ctl, ctl.reading)
            part.during("Enter", u)
            for k in ctl.arms:
                p, R = robot.kin[k].fk(ctl.plain.q[k])
                way[k].append((*(p + ctl.trim[k][:3]), *R[:, 0]))
        for k, w in way.items():
            w = np.array(w)
            back, axis = w[0, :3] - w[-1, :3], w[-1, 3:]
            self.assertAlmostEqual(np.linalg.norm(back[:2]), 2. * back[2] * np.linalg.norm(axis[:2]) / -axis[2], places=3)
            self.assertGreater(-float(back[:2] @ axis[:2]), .008)
            self.assertLess(np.linalg.norm(ctl.trim[k][:2]), 5e-4)
        part.during("Grip", 0.)
        self.assertLess(max(np.abs(ctl.trim[k][:2]).max() for k in ctl.arms), 1e-12)


class Guard(unittest.TestCase):
    def enter(self, force):
        """-> (what ended the run, phases sent, trims) of a mug hand that reads force(n) in tick n of "Enter"."""
        prog = cup()
        robot = attempts.Robot(prog.c, prog)
        ctl = control.make(copy.deepcopy(prog), robot.spec, robot.kin, gentle=True)
        tag, seg = ctl.arms[0], next(s for s in ctl.prog.segments if s.name == "Enter")
        ctl.k = round(seg.t0 / .005)
        r, said, trims = robot.connect(), [], []
        try:
            for n in range(round((seg.t1 - seg.t0) / .005) - 2):
                c = ctl.step(r)
                said.append(c.phase)
                trims.append(ctl.trim[tag][:3].copy())
                r = replace(r, t=r.t + .005, fresh=True, q=c.q, wrist_N={**r.wrist_N, tag: force(n)})
        except api.Stopped as stop:
            return stop, said, np.array(trims), ctl
        return None, said, np.array(trims), ctl

    def test_a_hand_that_runs_into_something_backs_off_and_stops(self):
        noise = np.random.default_rng(2).normal(0., .15, 400).repeat(2)
        for name, force in (("press", lambda n: -10. + noise[n] + 60. * (n > 150)), ("the cell breaks", lambda n: 50. if n > 150 else -10. + noise[n])):
            stop, said, trims, ctl = self.enter(force)
            self.assertIn("ran into something", str(stop), name)
            self.assertAlmostEqual(np.linalg.norm(trims[-1]), .02, places=4)
            self.assertEqual({p for p in said[153:]}, {"+Halt"}, name)
            self.assertLessEqual(.005 * sum(p == "+Halt" for p in said), attempts.allowance(ctl.prog, dict(gentle=True))["gentle"])
            self.assertNotIn("gentle", attempts.allowance(ctl.prog, {}))
            self.assertLess(np.abs(np.diff(trims, axis=0)).max(), 2.1e-4)

    def test_one_reading_does_not_end_the_run(self):
        noise = np.random.default_rng(2).normal(0., .15, 400).repeat(2)
        stop, said, trims, ctl = self.enter(lambda n: -10. + noise[n] + 60. * (150 <= n < 152))
        self.assertIsNone(stop)
        self.assertEqual(said.count("+Halt"), 2)
        self.assertEqual(np.abs(trims).max(), 0.)


class Clear(unittest.TestCase):
    def test_hands_rise_once_they_are_off_a_dish_and_come_back(self):
        case = sets.request("dev150", 18)
        prog = controllers.known(controllers.brief(case, {}), case["room"]).prog
        robot = attempts.Robot(dict(prog.c, mode="E"), prog)
        ctl = control.make(copy.deepcopy(prog), robot.spec, robot.kin, gentle=True)
        release, away = (next(s for s in ctl.prog.segments if s.name == n) for n in ("Release", "Withdraw"))
        part, up = ctl.parts[-1], []
        ctl.plain, ctl.reading = None, robot.connect()
        for name, seg in (("Release", release), ("Withdraw", away)):
            for u in np.arange(0., 1., .005 / (seg.t1 - seg.t0)):
                gap = min(.009 + .042 * u * (seg.t1 - seg.t0), .036) if name == "Release" else .036
                ctl.reading = replace(ctl.reading, jaw={"a": gap, "b": gap})
                part.rise(name, u)
                up.append((gap, ctl.trim["a"][2]))
        self.assertTrue(all(z == 0. for g, z in up if g < .0145))
        self.assertAlmostEqual(max(z for _, z in up), .002, places=6)
        self.assertGreater(next(z for g, z in up if g > .030), .0015)
        self.assertLess(up[-1][1], 2e-5)


class Softer(unittest.TestCase):
    """The prototypes of study 12, all off by default."""

    @classmethod
    def setUpClass(cls):
        case = sets.request("dev150", 11)           # a bin
        cls.bin = controllers.known(controllers.brief(case, {}), case["room"], land=1.8).prog

    def test_more_seconds_move_the_landing_of_a_dish_with_them(self):
        case = sets.request("dev150", 18)
        brief = controllers.brief(case, {})
        a = controllers.known(brief, case["room"]).prog
        b = controllers.known(brief, case["room"], pace=dict(plate=dict(Place=.8, Land=.6, Nothing=3.), bin=dict(Place=9.))).prog
        self.assertAlmostEqual(b.duration, a.duration + 1.4, places=4)
        for s, t in zip(a.segments, b.segments):
            np.testing.assert_array_equal(s.q1, t.q1)
            self.assertAlmostEqual(t.t1 - t.t0, s.t1 - s.t0 + dict(Place=.8, Land=.6).get(s.name, 0.), places=4)
        at = {s.name: s.t0 for s in b.segments}
        self.assertEqual([b.feedback.lift, b.feedback.begin, b.feedback.drop, b.feedback.land, b.feedback.release], [at[k] for k in ("Lift", "Tare", "Place", "Land", "Release")])

    def squeeze(self, **options):
        """{phase: [N asked of hand a]} on a robot that does what it is told and feels nothing."""
        robot = attempts.Robot(dict(self.bin.c, mode="E"), self.bin)
        ctl, r, out = control.make(copy.deepcopy(self.bin), robot.spec, robot.kin, gentle=options or True), robot.connect(), {}
        while (c := ctl.step(r)) is not None:
            out.setdefault(c.phase, []).append(c.jaw["a"].force_N)
            r = replace(r, t=r.t + .005, fresh=True, q={k: np.asarray(q) for k, q in c.q.items()}, jaw={k: .011 if g.force_N else g.open_m for k, g in c.jaw.items()})
        return out

    def test_a_bin_is_held_firmly_only_in_the_air_and_slips_down_at_the_end(self):
        full = float(self.bin.effort)
        old, new = self.squeeze(), self.squeeze(stand=.5 * full, fade=.6)
        self.assertEqual([max(old["Grip"]), max(old["Transfer"]), min(old["Land"])], [full] * 3)
        self.assertEqual([max(new["Grip"]), min(new["Transfer"]), new["Land"][0]], [.5 * full, full, full])
        self.assertTrue(all(y <= x + 1e-9 for x, y in zip(new["Land"], new["Land"][1:])))
        self.assertLess(new["Land"][-1], .5)
        self.assertTrue(all(x is None for x in new["Release"]))

    def test_the_whole_squeeze_is_there_before_the_bin_leaves_the_table(self):
        full = float(self.bin.effort)
        late, soon = self.squeeze(stand=.5 * full), self.squeeze(stand=.5 * full, firm=.3)
        self.assertEqual((late["Grip"][-1], late["Lift"][0], soon["Grip"][0] <= .5 * full), (.5 * full, .5 * full, True))
        self.assertAlmostEqual(soon["Lift"][0], full)
        self.assertEqual(soon["Grip"][-70], .5 * full)                  # .35 s before the lift not yet

    def test_a_bin_held_beside_its_middle_keeps_the_grip_that_braces_it(self):
        off = copy.deepcopy(self.bin)
        for s in off.segments:
            if getattr(s, "holds", None):           # both hands .028 along their walls
                (a, i), (b, j) = s.holds.values()
                way = np.append(.028 * np.array([b[1] - a[1], a[0] - b[0]]) / np.hypot(*(b - a)[:2]), np.zeros(len(a) - 2))
                s.holds = {k: (x + way, n) for k, (x, n) in s.holds.items()}
        self.assertAlmostEqual(core.lever(self.bin), 0., places=6)
        self.assertAlmostEqual(core.lever(off), .028, places=6)
        cup = sets.request("dev150", 0)
        self.assertEqual(core.lever(controllers.known(controllers.brief(cup, {}), cup["room"]).prog), 0.)
        full = float(self.bin.effort)
        on = dict(stand=.5 * full, firm=.3, edge=.3, follow=.001, fade=.6)
        self.assertNotEqual(self.squeeze(**on, middle=.01), self.squeeze())
        with mock.patch.object(gentle, "lever", lambda prog: .028):
            self.assertEqual(self.squeeze(**on, middle=.01), self.squeeze())
            self.assertNotEqual(self.squeeze(**on, middle=.03), self.squeeze())
        for prog, rests in ((off, False), (self.bin, True)):
            robot = attempts.Robot(dict(prog.c, mode="E"), prog)
            for options, want in ((True, False), (dict(rest=.01), rests)):
                self.assertEqual(control.make(copy.deepcopy(prog), robot.spec, robot.kin, centre=options).parts[0].rests, want)

    def test_hands_that_hold_a_bin_stand_still(self):
        """The joints read the same push all the time. With ``rest`` the hands follow it only until all four fingers have arrived."""
        prog = self.bin
        robot = attempts.Robot(dict(prog.c, mode="E"), prog)
        at = next(s.t0 for s in prog.segments if s.name == "Grip")
        moved = {}
        for rest in (0., .01):
            ctl, r = control.make(copy.deepcopy(prog), robot.spec, robot.kin, centre=dict(rest=rest)), robot.connect()
            part, seen = ctl.parts[0], []
            while (c := ctl.step(r)) is not None and c.phase != "Lift":
                t = ctl.k * ctl.step_s
                push = {k: np.linalg.pinv(part.aim(k, np.asarray(c.q[k]))) @ (5. * ctl.kin[k].fk(np.asarray(c.q[k]))[1][:, 1]) if t > at else np.zeros(6) for k in "ab"}
                r = replace(r, t=r.t + .005, fresh=True, q={k: np.asarray(q) for k, q in c.q.items()}, load=push, jaw={k: .011 if t > at + .5 else .050 for k in "ab"})
                seen.append(part.moved["a"])
            moved[rest] = seen
        self.assertAlmostEqual(moved[0.][-1], .022, places=4)
        self.assertLess(moved[.01][-1], .012)
        self.assertEqual(moved[.01][-1], moved[.01][-40])

    def test_the_first_edge_of_a_bin_slows_the_hands_and_loosens_them(self):
        """A support that carries a third of the bin and no more: the hands go on down with ``tread``, not with ``creep``."""
        full, sunk = float(self.bin.effort), {}
        for edge in (0., .3):
            robot = attempts.Robot(dict(self.bin.c, mode="E"), self.bin)
            ctl, r = control.make(copy.deepcopy(self.bin), robot.spec, robot.kin, gentle=dict(stand=.5 * full, firm=.3, edge=edge)), robot.connect()
            part, seen = ctl.parts[0], []
            with mock.patch.object(gentle.Gentle, "load", lambda self, k, name, plan, level, felt: (self.weight.setdefault(k, 3.), 1.7 if name in ("Place", "Land") and plan - self.put[k] < .001 else 0.)[1]):
                while (c := ctl.step(r)) is not None and c.phase != "Release":
                    if c.phase == "Land":
                        seen.append((part.level["a"] - part.put["a"], c.jaw["a"].force_N))
                    r = replace(r, t=r.t + .005, fresh=True, q={k: np.asarray(q) for k, q in c.q.items()}, jaw={k: .011 if g.force_N else g.open_m for k, g in c.jaw.items()})
            sunk[edge] = seen
        way = {k: v[0][0] - v[60][0] for k, v in sunk.items()}          # in .3 s
        self.assertAlmostEqual(way[0.], .3 * .0015, delta=5e-5)
        self.assertAlmostEqual(way[.3], .3 * .0005, delta=5e-5)
        self.assertEqual((sunk[0.][60][1], sunk[.3][60][1]), (full, .5 * full))


class Net(unittest.TestCase):
    """The descent of the spoon hand onto a table that the reading does not show."""

    def descend(self, cell, lazy=0., **settings):
        """``lazy``: m by which the arm starts below its command and stands still, as a lift does that rose last."""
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
                off = max(sunk, min(.0003, .001 * .005 * i - lazy)) if lazy else sunk
                here = robot.kin["a"].nudge(goal, (0., 0., off))[0] if off else goal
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

    def test_a_table_that_is_higher_than_the_search_stops_the_way_down(self):
        _, prog = spoon()
        robot = attempts.Robot(prog.c, prog)
        q = np.array(prog.at(next(x.t0 for x in prog.segments if x.name == "Grip"))[1][0])

        class World:
            kin, spec = robot.kin, robot.spec
        noise = np.random.default_rng(4).normal(0., .15, 200).repeat(2)
        for name, force, ends in (("table", lambda n: 30. * (n > 100), True), ("one reading", lambda n: 30. * (100 <= n < 102), False), ("breaks", lambda n: 1e3 * (n > 100), True)):
            ctl, log, sent = Fake(World, q), {}, []
            first = robot.connect()
            moves = (ctl.wait("Probe") for _ in range(200))
            steps = feel.careful(ctl, "a", feel.Settings(net=True), moves, log)
            try:
                for n, c in enumerate(steps):
                    sent.append(ctl.trim["a"][2])
                    ctl.reading = replace(first, t=.005 * n, fresh=True, wrist_N={"a": -10. + force(n) + noise[n] * (name != "breaks" or n < 100), "b": 0.})
                stop = None
            except api.Stopped as e:
                stop = e
            self.assertEqual(stop is not None, ends, name)
            if ends:
                self.assertIn("above the height", log["refused"])
                self.assertAlmostEqual(ctl.trim["a"][2], .02, places=6)
            else:
                self.assertEqual((set(sent), "refused" in log), ({0.}, False))
                self.assertGreaterEqual(len(sent), 200)

    def test_the_friction_of_a_lift_that_turns_round_is_not_a_table(self):
        found, stop, peak, log = self.descend(lambda f, i, r: f, lazy=.0006)
        self.assertIsNone(stop)
        self.assertLess(abs(found + .001), 3e-4)

    def test_a_reading_that_cannot_be_believed_ends_the_run_without_a_press(self):
        for name, cell, why in (("dead", lambda f, i, r: 0., "does not move"), ("stuck", lambda f, i, r: -9.7 if i > 200 else f, "does not move"),
                                ("gone", lambda f, i, r: None, "no force reading"), ("poor", lambda f, i, r: f + 2. * r.normal(), "noise"),
                                ("weak", lambda f, i, r: -10. + .03 * (f + 10.) + .1 * r.normal(), "holds the arm up")):
            found, stop, peak, log = self.descend(cell)
            self.assertIsInstance(stop, api.Stopped, name)
            self.assertIn(why, log["refused"], name)
            self.assertLess(peak, 10., name)
            self.assertIsNone(found, name)



class Names(unittest.TestCase):
    def test_no_setting_is_defined_twice(self):
        """The second line of a name wins without a word. On 30 December 2026 a prototype named ``deep`` took the ``deep`` of a hand that was handed the article, and every hand-over changed with all switches off."""
        import ast
        for path in sorted(Path(control.__file__).parent.glob("*.py")):
            for c in (x for x in ast.walk(ast.parse(path.read_text())) if isinstance(x, ast.ClassDef)):
                names = [x.target.id for x in c.body if isinstance(x, ast.AnnAssign)] + [x.name for x in c.body if isinstance(x, ast.FunctionDef) and not x.decorator_list]
                self.assertEqual(sorted(names), sorted(set(names)), (path.name, c.name))


if __name__ == "__main__":
    unittest.main()
