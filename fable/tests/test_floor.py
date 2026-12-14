"""Floor-tool cycle: model, rest state, base law, reference and scoring helpers (no full cycle)."""
import math
import unittest

import mujoco as mj
import numpy as np

from fable import kin
from fable.floor import batch, cycle, drive, model, run


class Machine(unittest.TestCase):
    def test_same_machine_as_household_benchmark(self):
        from fable import g7, world
        from robot import home_domain as domain
        case = dict(g7.requests({"cup"}, {"same"}, [0])[0], mode="M")
        ref = world.settings(case, domain.conditions(case))
        mine = model.settings(model.request())
        skip = {"room", "task", "seed", "mode", "model", "maneuver", "load_control"}
        self.assertEqual({k: v for k, v in ref.items() if k not in skip}, {k: v for k, v in mine.items() if k not in skip})
        self.assertEqual(mine["design"], "outboard155")

    def test_inherited_tool_constants(self):
        from robot import floor
        q = model.request(tool="stick")
        s = model.shape(q)
        self.assertEqual((s["head"], s["pole"], s["diameter"]), floor.TOOLS["stick"][:3])
        self.assertAlmostEqual(s["head"] + s["pole"], 3.2)
        self.assertAlmostEqual(sum(floor.TOOLS["swiffer"][:2]), .7)
        self.assertEqual(model.NECK, floor.NECK)


class Rest(unittest.TestCase):
    def test_leans_on_wall(self):
        for tool in ("stick", "swiffer"):
            r = model.passive(model.request(tool=tool), 6.)
            self.assertTrue(r["on_wall"] and not r["fallen"])
            self.assertLess(r["tail_travel"], 1e-4)
            self.assertAlmostEqual(r["lean"], model.lean_angle(model.request(tool=tool)), delta=.01)

    def test_falls_without_wall(self):
        r = model.passive(model.request(wall=False), 6.)
        self.assertTrue(r["fallen"])

    def test_inherited_stop_free_stands(self):
        r = model.passive(model.request(wall=False, stop=.13), 6.)
        self.assertFalse(r["fallen"])
        self.assertAlmostEqual(r["tilt"], .13, delta=.01)

    def test_inherited_skid_friction_does_not_hold_a_lean(self):
        r = model.passive(model.request(mu_head=.016), 8.)
        self.assertGreater(r["tail_travel"], .005)


class Geometry(unittest.TestCase):
    def test_tdt_reaches_goal(self):
        r = np.random.default_rng(3)
        for _ in range(50):
            a, b = r.uniform(-1, 1, 3) * (1, 1, 3), r.uniform(-1, 1, 3) * (1, 1, 3)
            for reverse in (None, False, True):
                t1, d, t2 = cycle.tdt(a, b, reverse)
                psi = a[2] + t1
                end = np.array([a[0] + d * math.cos(psi), a[1] + d * math.sin(psi), psi + t2])
                self.assertLess(np.hypot(*(end[:2] - b[:2])), 1e-9)
                self.assertLess(abs(drive.wrap(end[2] - b[2])), 1e-9)

    def test_hands_on_virtual_tube(self):
        p = (.82, .05, .1, cycle.OPERATE, 0., .002)
        poses = cycle.hand_poses("stick", p)
        pivot = np.array([p[0], p[1], model.NECK - p[5]])
        axis = np.array([math.sin(p[3]) * math.cos(p[2]), math.sin(p[3]) * math.sin(p[2]), math.cos(p[3])])
        for pose, s in zip(poses, model.HANDS["stick"]):
            np.testing.assert_allclose(pose[:3], pivot + s * axis, atol=1e-12)
            np.testing.assert_allclose(kin.hand_axes(pose)[:, 2], axis, atol=1e-12)   # pad axis along the tube

    def test_lanes_cover_patch(self):
        q = model.request()
        lane = cycle.lanes(q)
        width = 2 * model.shape(q)["half"][1]
        self.assertEqual(len(lane), 3)
        self.assertAlmostEqual(max(lane) + .5 * width, .5 * q["patch_w"] + cycle.SIDE)
        self.assertLess(max(np.diff(sorted(lane))), width)

    def test_coverage_counts_cells(self):
        q = model.request(leg=False)
        c = run.Coverage(q)
        self.assertEqual(c.fraction, 0.)
        x0, x1, y0, y1 = model.patch(q)
        for x in np.arange(x0, x1 + .01, .02):
            for y in cycle.lanes(q):
                c.add(x, q["patch_y"] + y, 0.)
        self.assertEqual(c.fraction, 1.)

    def test_wilson(self):
        lo, hi = run.wilson(30, 30)
        self.assertAlmostEqual(lo, .8865, places=3)
        self.assertEqual(hi, 1.)
        lo, hi = run.wilson(0, 30)
        self.assertAlmostEqual(hi, .1135, places=3)


class Planning(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.q = model.request()
        cls.rest = model.passive(cls.q, 4.)
        cls.c, cls.b, cls.m, cls.v, _ = model.build(cls.q, cls.rest)
        cls.ref = cycle.plan(cls.q, cls.rest, cls.b, cls.m)

    def test_reference_is_feasible_and_ordered(self):
        ref = self.ref
        self.assertTrue(ref.check["feasible"])
        order = [n for n, _, _ in ref.spans]
        for a, b in zip(("approach_turn", "pinch", "tilt_back", "push", "tilt_up", "release", "retreat"),
                        ("pinch", "tilt_back", "push", "tilt_up", "release", "retreat", "watch")):
            self.assertLess(order.index(a), order.index(b))
        self.assertGreaterEqual(ref.span("watch")[1] - ref.span("watch")[0], 5.)
        self.assertLessEqual(ref.check["speed_ratio"], 1.001)

    def test_seam_is_crossed_in_the_air_on_the_way_up_only(self):
        ref, q = self.ref, self.q
        hx = model.shape(q)["hx"]
        ref.seam = "over"
        lift, firm = ref.seam_lift(q["seam_x"])
        self.assertAlmostEqual(lift, q["rise"] + cycle.CLEAR, places=6)       # clear of the rug above the edge
        self.assertTrue(firm)
        self.assertEqual(ref.seam_lift(q["seam_x"] - hx - cycle.BEFORE - cycle.RAMP - .06), (0., False))
        far, firm = ref.seam_lift(q["seam_x"] + hx + cycle.AFTER + cycle.RAMP + .01)
        self.assertAlmostEqual(far, q["rise"], places=6)                      # back on the rug
        self.assertFalse(firm)
        ref.seam = True
        self.assertEqual(ref.seam_lift(q["seam_x"]), (.5 * q["rise"], False))  # inherited profile on the way down

    def test_both_hands_firm_only_in_transport_and_over_the_seam(self):
        ref = self.ref
        self.assertEqual(len(ref.firmed), len(ref.goals))
        level = lambda name: {f for f, n in zip(ref.firmed, ref.names) if n == name}
        self.assertEqual(level("carry_turn"), {True})                        # the stick is carried
        self.assertEqual(level("pull"), {False})
        self.assertEqual(level("tilt_back"), {False})
        self.assertEqual(level("push"), {True, False})                       # firm only across the seam
        self.assertEqual(level("reseat"), {"loose"})                         # both hands light to re-seat

    def test_mop_trails_on_the_floor_and_hops(self):
        q = model.request(tool="swiffer", rise=.002)
        rest = model.passive(q, 4.)
        c, b, m, v, _ = model.build(q, rest)
        ref = cycle.plan(q, rest, b, m)
        names = [n for n, _, _ in ref.spans]
        self.assertEqual(names.count("hop_up"), 2)
        self.assertNotIn("pick_up", names)
        self.assertEqual({f for f, n in zip(ref.firmed, ref.names) if n == "carry_turn"}, {False})
        self.assertNotIn("reseat", names)
        self.assertTrue(ref.check["feasible"])

    def test_base_reference_is_turns_and_lines(self):
        base = self.ref.base
        step = np.diff(base[:, :2], axis=0)
        dist = np.hypot(*step.T)
        moving = dist > 1e-7
        heading = np.arctan2(step[moving, 1], step[moving, 0])
        along = np.abs(np.sin(heading - base[1:][moving, 2]))       # motion is along the heading (either sense)
        self.assertLess(along.max(), 1e-6)
        turning = np.abs(drive.wrap(np.diff(base[:, 2]))) > 1e-9
        self.assertFalse((turning & moving).any())                  # never both at once

    def test_head_returns_to_mark(self):
        ref = self.ref
        k = ref.index(ref.span("tilt_up")[1] - .005)
        x, y = ref.head_world(ref.base[k], ref.tool[k])
        np.testing.assert_allclose((x, y), self.rest["pivot"][:2], atol=1e-6)

    def test_screen_passes_nominal_and_refuses_blocked_lane(self):
        screen = cycle.Screen(self.b, self.m, self.rest)
        self.assertGreater(screen.run(self.ref, float(self.v.qpos[2]), every=.5), .008)
        q = model.request(leg_gap=-.10)                             # a chair leg inside the outer lane
        c, b, m, v, _ = model.build(q, self.rest)
        ref = cycle.plan(q, self.rest, b, m)
        with self.assertRaises(cycle.Refusal):
            cycle.Screen(b, m, self.rest).run(ref, float(v.qpos[2]), every=.25)

    def test_refuses_tool_out_of_reach(self):
        rest = dict(self.rest, lean=.5)
        with self.assertRaises(cycle.Refusal):
            cycle.plan(self.q, rest, self.b, self.m)


class Base(unittest.TestCase):
    def test_turn_and_drive_tracks_reference(self):
        from robot.wrist_load import on_path
        q = model.request()
        rest = model.passive(q, 2.)
        c, b, m, v, _ = model.build(q, rest)
        servo = drive.loop(b, m, v, c)
        self.assertIs(type(servo), drive.FloorServo)
        hold = v.qpos[servo.q].copy()
        ref = cycle.Reference(q, cycle.arms_of(b, m))
        ref.velocity = np.asarray(b.d.velocity, dtype=float)
        ref.start((drive.AXLE, 0., 0.), hold)
        ref.seg("turn", 1., turn=.5).seg("line", 1., line=.2).seg("hold", .3).finish()
        steps = round(ref.duration / m.opt.timestep)
        wrist = on_path(servo, c, steps, ref.phase)
        for i in range(steps):
            t = i * m.opt.timestep
            if t + 1e-7 >= servo.next:
                k = ref.index(t)
                servo.base_ref, servo.base_ff = ref.base[k], ref.ff[k]
                servo.drive(ref.goals[k])
            wrist.drive.update(i)
            mj.mj_step(m, v)
            wrist.sample()
        err = drive.axle_pose(v) - ref.base[-1]
        self.assertLess(np.hypot(*err[:2]), .005)
        self.assertLess(abs(err[2]), .01)
        self.assertAlmostEqual(ref.base[-1][0], drive.AXLE + .2 * math.cos(.5), places=6)
        self.assertLess(servo.track_error, .01)

    def test_mode_e_uses_dead_reckoning(self):
        self.assertTrue(issubclass(drive.FloorInstrumented, drive.FloorServo))
        from robot.instruments import Instrumented
        self.assertEqual(drive.FloorInstrumented.__mro__[1], Instrumented)


class Drag(unittest.TestCase):
    def test_running_resistance_stops_when_the_head_leaves_the_floor(self):
        from types import SimpleNamespace
        q = model.request(tool="swiffer")
        v = SimpleNamespace(qvel=np.array([.2, 0., 0., 0., 0., 0.]))
        drag = np.zeros(6)
        head = SimpleNamespace(xpos=np.array([1., 0., model.NECK]))
        model.apply_drag(q, v, head, 0, drag)
        self.assertLess(drag[0], -.5 * q["resistance"] * .72)               # opposes the motion on the floor
        head.xpos[2] = model.NECK + .004
        model.apply_drag(q, v, head, 0, drag)
        self.assertEqual(drag[0], 0.)                                       # carried: no load
        head.xpos[:] = (q["seam_x"] + .2, 0., model.NECK + q["rise"] + .001)
        model.apply_drag(q, v, head, 0, drag)
        self.assertLess(drag[0], -.5 * q["resistance"])                     # on the rug: full load


class Requests(unittest.TestCase):
    def test_draw_is_deterministic_and_in_range(self):
        for tool in ("stick", "swiffer"):
            a, b = batch.draw(tool, 53101), batch.draw(tool, 53101)
            self.assertEqual(a, b)
            self.assertNotEqual(a, batch.draw(tool, 53102))
            for name, (lo, hi) in {**batch.RANGES["common"], **batch.RANGES[tool]}.items():
                self.assertTrue(lo <= a[name] <= hi, name)


if __name__ == "__main__":
    unittest.main()
