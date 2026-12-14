"""Fast checks of the wiping skill: profiles, force trim, stroke choice, grasp geometry and one plan per task."""
import unittest
from types import SimpleNamespace

import numpy as np

from robot import home_domain as domain

from fable import g7, kin, skills, skills_wipe as wipe


class Profile(unittest.TestCase):
    def test_ramp_is_a_unit_move_with_a_constant_speed_middle(self):
        r = .10
        u = np.linspace(0., 1., 2001)
        s, rate = np.array([wipe.ramp(x, r) for x in u]).T
        self.assertAlmostEqual(s[0], 0.)
        self.assertAlmostEqual(s[-1], 1.)
        self.assertTrue(np.all(np.diff(s) >= -1e-12))
        middle = (u > r) & (u < 1. - r)
        self.assertTrue(np.allclose(rate[middle], 1. / (1. - r)))
        self.assertLess(np.abs(np.gradient(s, u) - rate).max(), 2e-3)
        self.assertAlmostEqual(rate[0], 0.)
        self.assertAlmostEqual(rate[-1], 0.)


class FakeRig:
    """Spring contact under a wrist that reads 10 N when the hand hangs free."""
    def __init__(self, stiffness=13000., weight=10., delay=0):
        self.k, self.w = stiffness, weight
        self.forces = [np.zeros(3), np.zeros(3)]
        self.servo = SimpleNamespace(delay=delay)
        self.gap = .0005

    def read(self, z):
        self.forces[0][2] = self.w - max(0., self.k * (-z - self.gap))


class Trim(unittest.TestCase):
    def run_phases(self, reg, rig, phases, start=0.):
        t, z, trace = start, 0., []
        for name, seconds in phases:
            for _ in range(round(seconds * 200)):
                rig.read(z)
                goals = reg(t, name, np.zeros((2, 6)), rig.servo, rig)
                z = goals[0, 0]
                trace.append((name, z, rig.w - rig.forces[0][2]))
                t += .005
        return trace

    def test_press_reaches_the_band_and_place_unloads(self):
        for delay in (0, 5):
            rig = FakeRig(delay=delay)
            reg = wipe.Regulator("a", 7, target=7., band=1.)
            trace = self.run_phases(reg, rig, [("Lower", .2), ("Tare", .6), ("Press", 2.2), ("Wipe", 4.),
                                               ("Place", 1.8), ("Release", .5), ("Withdraw", 1.7)])
            lower = [z for name, z, _ in trace if name in ("Lower", "Tare")]
            self.assertEqual(max(map(abs, lower)), 0.)
            wiped = np.array([f for name, _, f in trace if name == "Wipe"])
            self.assertGreater(wiped.min(), 4.5)
            self.assertLess(wiped.max(), 10.)
            pressed = np.array([f for name, _, f in trace if name == "Press"])
            self.assertLess(pressed.max(), 12.)
            placed = [f for name, _, f in trace if name == "Place"][-1]
            self.assertLess(placed, 2.5)
            steps = np.abs(np.diff([z for _, z, _ in trace]))
            self.assertLessEqual(steps.max(), reg.rate * .01 + 1e-9)
            self.assertAlmostEqual(trace[-1][1], 0., places=6)

    def test_travel_is_limited_without_contact_and_state_resets_on_a_new_run(self):
        rig = FakeRig(stiffness=0.)
        reg = wipe.Regulator("a", 7, down=.004)
        trace = self.run_phases(reg, rig, [("Tare", .6), ("Press", 2.), ("Wipe", 6.)])
        self.assertAlmostEqual(min(z for _, z, _ in trace), -.004)
        again = self.run_phases(reg, rig, [("Tare", .6)])
        self.assertEqual(again[0][1], 0.)
        self.assertEqual(reg.zero, None)

    def test_only_the_selected_arm_lift_is_trimmed(self):
        rig = FakeRig()
        reg = wipe.Regulator("b", 7)
        rig.forces[1] = rig.forces[0]
        self.run_phases(reg, rig, [("Tare", .6), ("Press", 1.)])
        rig.read(0.)
        goals = reg(1.7, "Press", np.zeros((2, 6)), rig.servo, rig)
        self.assertEqual(np.count_nonzero(goals), 1)
        self.assertLess(goals[1, 0], 0.)


class Strokes(unittest.TestCase):
    def setUp(self):
        self.pick = wipe.Wipe.strokes

    def stub(self, travel):
        return SimpleNamespace(travel=travel)

    def test_strokes_return_to_the_start_and_cover_the_travel(self):
        for forward, back in ((.109, .109), (.109, 0.), (0., .109), (.050, .036), (.036, 0.), (.068, .068)):
            for travel in (.136, .200):
                ends = self.pick(self.stub(travel), forward, back)
                self.assertEqual(ends[-1], 0.)
                self.assertGreaterEqual(sum(abs(b - a) for a, b in zip([0., *ends], ends)), travel - 1e-9)
                self.assertLessEqual(max(ends), forward + 1e-12)
                self.assertGreaterEqual(min(ends), -back - 1e-12)

    def test_blocked_on_both_sides_is_refused(self):
        self.assertIsNone(self.pick(self.stub(.2), 0., 0.))

    def test_free_side_is_used(self):
        self.assertEqual(self.pick(self.stub(.2), 0., .109), [-.1, 0.])
        self.assertEqual(self.pick(self.stub(.2), .109, .109), [.1, 0.])


class Grasps(unittest.TestCase):
    def test_brush_pads_stay_on_the_dry_handle(self):
        for h in (.080, .104):
            d = dict(item="palmbrush", dims=[.0635, .0635, h, .118], neighbors=[], yaw=0.)
            origin = np.array([.8, .15, .8])
            grasps = wipe.brush_grasps(d, origin, [0., .33])
            kinds = {g.family[:3] for g in grasps}
            self.assertEqual(kinds, {"top", "sid", "p1.", "p0."})
            for g in grasps:
                if g.family.startswith("side"):
                    # Upright pads are 104 mm tall: their lower edge clears the wet stock.
                    self.assertGreaterEqual(g.tcp[2] - origin[2] - .052, .406 * h + .002)
                    self.assertEqual(g.tcp[4], 0.)
                if g.family.startswith("top"):
                    self.assertGreaterEqual(g.tcp[2] - origin[2] - .029, .406 * h + .002 - 1e-9)

    def test_sponge_noses_start_well_above_the_worktop(self):
        d = dict(item="scrubber", dims=[.1, .053, .034, .08], yaw=.4)
        origin = np.array([.8, .15, .8])
        grasps = wipe.sponge_grasps(d, origin, 20.)
        self.assertTrue(grasps)
        for g in grasps:
            if g.family.startswith("top"):
                self.assertGreaterEqual(g.tcp[2] - origin[2] - .029, .008)
            self.assertAlmostEqual(abs(float(kin.wrap(g.tcp[3] - d["yaw"]))) % np.pi, 0., places=6)
            self.assertEqual(g.force, 20.)


class Plans(unittest.TestCase):
    def plan(self, task, **options):
        case = dict(g7.requests({task}, {"same"})[0], mode="M")
        room = domain.conditions(case)
        skill = skills.make(case, room, **options)
        self.assertIsInstance(skill, wipe.Wipe)
        return room, skill, skill.plan()

    def tcp(self, prog, t):
        i = "ab".index(prog.primary)
        _, q, base, _, _ = prog.at(t)
        return kin.forward(prog.arms[prog.primary], q[i], (base, 0., 0.))

    def check_common(self, room, skill, prog):
        self.assertIsNotNone(prog)
        self.assertTrue(prog.check["feasible"])
        for name in ("Grip", "Release", "Wipe", "Press", "Place", "Withdraw"):
            self.assertIn(name, prog.names)
        self.assertLess(prog.names.index("Grip"), prog.names.index("Wipe"))
        self.assertLess(len(prog.names) - 1 - prog.names[::-1].index("Wipe"), prog.names.index("Release"))
        take, release = prog.names.index("Grip") + 1, prog.names.index("Release")
        self.assertTrue(all(prog.grips[take:release]))
        self.assertEqual(prog.grips[release], "")
        wiped = [s for s in prog.segments if s.name == "Wipe"]
        start = self.tcp(prog, wiped[0].t0)
        end = self.tcp(prog, wiped[-1].t1)
        self.assertLess(np.linalg.norm(end[:3] - start[:3]), 1e-6)
        travel = sum(abs(self.tcp(prog, s.t1)[0] - self.tcp(prog, s.t0)[0]) for s in wiped)
        self.assertGreaterEqual(travel, skill.travel - 1e-6)
        summary = skill.summary()
        self.assertEqual(set(summary), {"tried", "stages", "deepest", "witnesses"})
        self.assertGreaterEqual(summary["tried"], 1)
        return wiped

    def test_palm_brush_plan_presses_by_a_fixed_depth(self):
        room, skill, prog = self.plan("palmbrush")
        wiped = self.check_common(room, skill, prog)
        self.assertIsNone(prog.feedback)
        grip = self.tcp(prog, prog.segments[prog.names.index("Grip")].t0)
        self.assertAlmostEqual(grip[2] - self.tcp(prog, wiped[0].t0)[2], skill.depth, places=6)
        self.assertGreater(skill.depth, .0015)
        self.assertLess(skill.depth, .0040)
        self.assertGreaterEqual(prog.screen, 0.)
        # In an open room the pinch closes along the stroke (hand heading across it).
        self.assertLessEqual(abs(np.cos(grip[3])), wipe.ACROSS)

    def test_brush_pinches_closing_along_the_stroke_are_tried_first(self):
        case = dict(g7.requests({"palmbrush"}, {"both"})[0], mode="M")
        room = domain.conditions(case)
        skill = skills.make(case, room)
        origin = np.array([room["x"] + room["drive"], room["y"], room["z"]])
        first, rest = skill.tiers(origin)
        self.assertTrue(first and rest)
        self.assertTrue(all(abs(np.cos(g.tcp[3])) <= wipe.ACROSS for g in first))
        self.assertTrue(all(abs(np.cos(g.tcp[3])) > wipe.ACROSS for g in rest))
        self.assertEqual({g.family[:3] for g in first}, {"top", "sid", "p1.", "p0."})
        self.assertIn(np.pi / 2., {float(g.tcp[3]) for g in first})
        self.assertTrue(all(g.force == skill.squeeze for g in first))
        self.assertTrue(all(g.force == skill.firm > skill.squeeze for g in rest))
        turn = [abs(np.cos(g.tcp[3])) for g in rest]
        self.assertTrue(all(b >= a - 1e-3 for a, b in zip(turn, turn[1:])))
        case = dict(g7.requests({"scrubber"}, {"both"})[0], mode="M")
        room = domain.conditions(case)
        self.assertEqual(len(skills.make(case, room).tiers(origin)), 1)

    def test_scrubber_plan_wipes_slowly_at_constant_speed_with_force_trim(self):
        room, skill, prog = self.plan("scrubber")
        wiped = self.check_common(room, skill, prog)
        self.assertIsInstance(prog.feedback, wipe.Regulator)
        self.assertIn("Tare", prog.names)
        limit = .5 * skill.press / (wipe.SLIDE * room["dims"][3] * wipe.ROUGH)
        self.assertAlmostEqual(skill.speed, limit)
        for seg in wiped:
            t = np.linspace(seg.t0, seg.t1, 400)
            x = np.array([self.tcp(prog, v)[0] for v in t])
            speed = np.abs(np.gradient(x, t))
            self.assertLessEqual(speed.max(), limit * 1.02)
            middle = speed[80:-80]
            self.assertLess(middle.max() - middle.min(), .02 * limit)
        self.assertEqual(prog.effort, skill.squeeze)

    def test_moves_with_little_clearance_are_slowed(self):
        case = dict(g7.requests({"scrubber"}, {"room"})[0], mode="M")
        room = domain.conditions(case)
        prog = skills.make(case, room).plan()
        self.assertIsNotNone(prog)
        self.assertTrue(prog.check["feasible"])
        near = prog.notes["near_mm"]
        self.assertEqual(set(near), {"transit", "enter", "withdraw", "route"})
        self.assertGreaterEqual(min(near.values()), 1000. * wipe.NEAR - .1)
        for name, key, base in (("Enter", "enter", 1.5), ("Withdraw", "withdraw", 1.68)):
            seg = prog.segments[prog.names.index(name)]
            least = base * (wipe.SLOW if near[key] < 1000. * wipe.SAFE else 1.)
            self.assertGreaterEqual(seg.t1 - seg.t0, least - 1e-6)

    def test_options_reach_the_skill(self):
        room, skill, prog = self.plan("scrubber", press=8., squeeze=16., travel=.15)
        self.assertEqual(prog.feedback.target, 8.)
        self.assertEqual(prog.effort, 16.)
        self.assertGreaterEqual(sum(abs(b - a) for a, b in zip([0., *prog.notes["stroke_mm"]],
                                                                 prog.notes["stroke_mm"])), 150. - 1e-6)


if __name__ == "__main__":
    unittest.main()
