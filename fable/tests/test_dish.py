"""Dishwasher service without the door bracket: planning copy, door geometry, reference, runner.

Kinematic and bookkeeping checks only (no dynamics): whole cycles are run by
``fable.dish_batch``.
"""
import json
import math
from types import SimpleNamespace
import unittest

import mujoco as mj
import numpy as np

from robot import appliance as app, cycle, instruments
from robot.run import expand

from fable import dish_batch, kin, skills_dish as sd
from fable.g7 import ROOT

_CACHE = {}


def case(task="load", index=0, mode="M"):
    cases = expand(json.loads((ROOT / "scenes" / f"{task}check.json").read_text()))
    return [c for c in cases if c["mode"] == mode][index]


def reference():
    if "ref" not in _CACHE:
        _CACHE["ref"] = sd.Reference(sd.setup(case()))
    return _CACHE["ref"]


def belt_world():
    if "belt" not in _CACHE:
        _CACHE["belt"] = sd.CycleWorld(dict(case(), extension=False))
    return _CACHE["belt"]


class PlanningCopy(unittest.TestCase):
    def test_index_is_the_set_up_of_world(self):
        """``CycleWorld._index`` must leave a household ``World`` exactly as its own
        constructor did: margins, body margins, exact box pairs, construction neighbours."""
        from fable.tests.test_world import sink_world
        w = sink_world()
        w.v.qpos[:] = w.home
        mj.mj_kinematics(w.m, w.v)
        before = dict(geom=w.m.geom_margin.copy(), body=w.m.body_margin.copy(), a=w.box_a.copy(), b=w.box_b.copy(),
                      i=w.box_i.copy(), j=w.box_j.copy(), size=w.box_size.copy(), builtin=dict(w.builtin))
        w.m.geom_margin[:] = 0.
        w.m.body_margin[:] = 0.
        w.builtin = None
        sd.CycleWorld._index(w)
        np.testing.assert_array_equal(w.m.geom_margin, before["geom"])
        np.testing.assert_array_equal(w.m.body_margin, before["body"])
        for key, value in (("a", w.box_a), ("b", w.box_b), ("i", w.box_i), ("j", w.box_j), ("size", w.box_size)):
            np.testing.assert_array_equal(value, before[key])
        self.assertEqual(set(w.builtin), set(before["builtin"]))
        for key, value in before["builtin"].items():
            self.assertAlmostEqual(w.builtin[key], value, places=9)

    def test_queries_are_inherited_from_world(self):
        from fable.world import World
        for name in ("contacts", "clearance", "housing"):
            self.assertIs(getattr(sd.CycleWorld, name), getattr(World, name))

    def test_rail_follows_the_inherited_door(self):
        w = belt_world()
        for angle in (0., .4, 1.1, app.SWING):
            w.set(opening=(angle, 0.))
            np.testing.assert_allclose(sd.rail(angle), w.v.geom("pull").xpos, atol=1e-9)
        np.testing.assert_allclose(sd.rail(app.SWING), [.342, -.165, .130], atol=1e-3)

    def test_kinematics_match_the_model(self):
        w = reference().w
        arm = w.arms["b"]
        pose = sd.rail_pose(.6, .3, .010)
        q, margin = kin.inverse(arm, pose, (-.05, 0., 0.), 1)
        self.assertGreater(margin, 0.)
        np.testing.assert_allclose(kin.forward(arm, q, (-.05, 0., 0.))[:3], pose[:3], atol=2e-6)
        # The plant of a "variation" request is built with seeded tolerances, so the planning
        # copy of that plant differs from the nominal kinematics by fractions of a millimetre.
        w.set(None, q, (-.05, 0., 0.), opening=(.6, 0.))
        np.testing.assert_allclose(w.v.site("btcp").xpos, pose[:3], atol=1e-3)

    def test_door_panel_is_room_while_the_rail_is_gripped(self):
        w = reference().w
        w.focus("door")
        self.assertFalse(w.article[w.m.geom("door").id])
        self.assertTrue(w.article[w.m.geom("pull").id])
        self.assertTrue(w.handle[w.m.geom("pull").id])
        self.assertEqual(int(w.handle.sum()), 1)


class DoorStudy(unittest.TestCase):
    PITCH = np.radians(np.arange(-10., 31., 10.))
    BASES = np.arange(-.50, .051, .075)

    def test_checkpoint_body_cannot_hold_the_rail_near_horizontal(self):
        """The belt body (lift stop 0.23 m) has no clear rail pinch at 85 or 90 degrees."""
        clear, _, _ = sd.door_map(belt_world(), np.radians([85., 90.]), self.PITCH, self.BASES, shift=.010)
        self.assertLess(clear.max(), 0.)

    def test_study_body_holds_the_rail_to_86_degrees_not_90(self):
        w = reference().w
        clear, _, _ = sd.door_map(w, np.radians([60., 86., 90.]), self.PITCH, self.BASES, shift=.010)
        self.assertGreater(clear[0].max(), .010)
        self.assertGreater(clear[1].max(), .005)       # 12 mm on the fine map of the notes
        self.assertLess(clear[2].max(), .002)


class CheckpointBody(unittest.TestCase):
    def test_reference_is_refused_on_the_belt_body(self):
        """No bracket-free attempt is made on the checkpoint's body: the planner refuses."""
        ref = sd.Reference(dict(case(), extension=False))
        self.assertFalse(ref.feasible)
        self.assertIn("refused", ref.report)


class ReferencePlan(unittest.TestCase):
    def test_door_stages_keep_five_millimetres(self):
        ref = reference()
        self.assertTrue(ref.feasible, ref.report)
        moves = [k for k, v in ref.report.items() if isinstance(v, tuple)]
        self.assertEqual(len(moves), 11)
        for key in moves:
            self.assertGreaterEqual(ref.report[key][0], 5., key)
        self.assertAlmostEqual(ref.door.knots[0], app.BASE, places=9)
        self.assertLess(ref.door.knots[-1], app.BASE - .10)

    def test_stage_interface_and_marks(self):
        ref = reference()
        for stage, goal in ((ref.open, app.SWING), (ref.close, 0.)):
            t = stage.path.t
            self.assertTrue(all(b > a for a, b in zip(t[1:], t[2:])), t)
            self.assertLess(t[2], stage.release)                       # enter before release
            self.assertLess(stage.release, stage.path.duration)
            self.assertEqual(stage.grip(), "pull")
            self.assertEqual(stage.goal, goal)
            self.assertFalse(stage.asset["extension"])
            self.assertEqual(stage.half, .016)
        start, hold, ramp, zero = ref.close.trim
        self.assertLess(start, hold)
        self.assertAlmostEqual(hold, ref.close.path.t[1])              # jaws close after the trim settles
        self.assertLess(zero, ref.close.path.t[2])                     # trim gone before the hold is scored
        # Scored release distance: the hand ends at least 60 mm from the rail centre.
        self.assertGreater(np.linalg.norm(ref.open.pose(ref.open.t)[:3] - sd.rail(app.SWING)), .065)
        self.assertGreater(np.linalg.norm(ref.close.pose(ref.close.t)[:3] - sd.rail(0.)), .065)

    def test_rail_stays_inside_the_drift_gate_while_held(self):
        ref = reference()
        swing = next(m for _, _, m in ref.open.items if m is not None and m.kind == "door")
        for s in np.linspace(0., 1., 21):
            q, base = swing.at(s)
            hand = kin.forward(ref.arm, q, (base, 0., 0.))[:3]
            self.assertLess(np.linalg.norm(hand - sd.rail(swing.angle(s))), .0105)

    def test_speed_limits_of_the_reference(self):
        ref = reference()
        for stage in (ref.open, ref.close):
            times = np.arange(0., stage.t, .02)
            q = np.stack([stage.state(u)[0] for u in times])
            base = np.array([stage.state(u)[1] for u in times])
            rate = np.diff(q, axis=0) / .02
            self.assertLess((-rate[:, 0]).max(), .12)                  # scored lift descent
            self.assertLess(np.abs(np.diff(base)).max() / .02, sd.BASE_SPEED * 1.05)
            self.assertTrue((np.abs(rate) <= ref.velocity * 1.02).all())

    def test_program_is_continuous_and_inside_the_time_gate(self):
        ref = reference()
        stages, total, *_ = ref.program(dict(ref.c))
        self.assertEqual([s.name for s in stages if s.name in cycle.STAGES], list(cycle.STAGES))
        self.assertLess(total, 150.)
        for a, b in zip(stages, stages[1:]):
            end, begin = a.pose(a.path.duration), b.pose(0.)
            self.assertLess(np.linalg.norm(np.asarray(end)[:3] - np.asarray(begin)[:3]), .002, (a.name, b.name))
            base_a = a.base_at(a.path.duration)[0] if hasattr(a, "base_at") else app.BASE
            base_b = b.base_at(0.)[0] if hasattr(b, "base_at") else app.BASE
            self.assertAlmostEqual(base_a, base_b, places=6)
        names = [s.name for s in stages]
        self.assertEqual(names[1], "transit")
        self.assertEqual(names[-2], "transit")

    def test_wrapping_is_removed_afterwards(self):
        ref = reference()
        with ref.installed():
            self.assertIsNot(cycle.program, sd.ORIGINAL_PROGRAM)
            with sd.inherited():
                self.assertIs(cycle.program, sd.ORIGINAL_PROGRAM)
                self.assertIs(instruments.loop, sd.ORIGINAL_LOOP)
            self.assertIsNot(instruments.loop, sd.ORIGINAL_LOOP)
        self.assertIs(cycle.program, sd.ORIGINAL_PROGRAM)
        self.assertIs(instruments.loop, sd.ORIGINAL_LOOP)

    def test_trim_cancels_a_steady_lag_and_leaves(self):
        ref = reference()
        stage = SimpleNamespace(trim=(1., 2., 2.3, 2.6))
        servo = SimpleNamespace(d=SimpleNamespace(rate=200.))
        pose = sd.rail_pose(1.5, .07, .010)
        axis = np.array([math.cos(pose[4]), 0., -math.sin(pose[4])])
        state = {"sent": pose.copy()}
        original = ref.measured
        ref.measured = lambda _: np.concatenate([state["sent"][:3] - .004 * axis, pose[3:]])   # 4 mm behind
        try:
            ref.offset = 0.
            self.assertTrue(np.array_equal(ref.trim(servo, stage, .5, pose), pose))
            for u in np.arange(1., 2., 1 / 200.):
                state["sent"] = ref.trim(servo, stage, u, pose)
            self.assertAlmostEqual(float((state["sent"][:3] - pose[:3]) @ axis), .004, delta=2e-4)
            held = ref.trim(servo, stage, 2.2, pose)
            np.testing.assert_allclose(held, state["sent"], atol=1e-12)
            np.testing.assert_allclose(ref.trim(servo, stage, 2.6, pose), pose, atol=1e-12)
            ref.measured = lambda _: np.concatenate([pose[:3] - .050 * axis, pose[3:]])
            ref.offset = 0.
            for u in np.arange(1., 2., 1 / 200.):
                out = ref.trim(servo, stage, u, pose)
            self.assertAlmostEqual(float((out[:3] - pose[:3]) @ axis), ref.TRIM_LIMIT, places=9)
        finally:
            ref.measured = original
            ref.offset = 0.


class Batches(unittest.TestCase):
    def test_check_cases_are_the_first_seeds_in_file_order(self):
        cases = dish_batch.check_cases(3)
        self.assertEqual([(c["task"], c["seed"]) for c in cases],
                         [("load", 23000), ("load", 23001), ("load", 23002),
                          ("unload", 24000), ("unload", 24001), ("unload", 24002)])
        self.assertTrue(all(c["extension"] for c in cases))            # the hardware is set by the runner

    def test_wide_cases_are_fixed_and_inside_their_ranges(self):
        a, b = dish_batch.wide_cases(4), dish_batch.wide_cases(4)
        self.assertEqual(a, b)
        self.assertEqual([c["seed"] for c in a], [31000, 31001, 31002, 31003, 32000, 32001, 32002, 32003])
        for c in a:
            for key, (lo, hi) in dish_batch.WIDE.items():
                self.assertTrue(lo <= c[key] <= hi, key)
            self.assertEqual(c["thickness"], .010 if c["radius"] < .115 else .012)
            # The open door must rest on its stop: gravity at horizontal above the spring.
            self.assertGreater(6. * 9.81 * .289, c["spring"] * app.SWING)

    def test_partial_sequences(self):
        windows = [("dooropen", 0., 20.), ("transit", 20., 30.), ("rackout", 30., 40.), ("transfer", 40., 80.),
                   ("rackin", 80., 90.), ("transit", 90., 100.), ("doorclose", 100., 120.)]
        full = list(dish_batch.STAGES)
        self.assertEqual(dish_batch.partial(dict(event_s={}), windows), full)
        self.assertEqual(dish_batch.partial(dict(event_s={"final": 120.}), windows), full)
        self.assertEqual(dish_batch.partial(dict(event_s={"collision": 25.}), windows), ["dooropen"])
        self.assertEqual(dish_batch.partial(dict(event_s={"rackout_grip": 35.}), windows), ["dooropen"])
        self.assertEqual(dish_batch.partial(dict(event_s={"doorclose_drift": 110., "final": 120.}), windows),
                         full[:4])
        self.assertEqual(dish_batch.partial(dict(event_s={"dooropen_acquire": 1.5}), windows), [])

    def test_edge_cases_change_one_door_parameter(self):
        base = case()
        cases = dish_batch.edge_cases()
        self.assertEqual(len(cases), len(dish_batch.EDGE))
        for c, change in zip(cases, dish_batch.EDGE):
            differs = {k for k in c if k not in ("seed", "mode") and c[k] != base.get(k)}
            self.assertEqual(differs, set(change))

    def test_door_only_runs_ignore_the_plate_gate(self):
        windows = [("dooropen", 0., 25.), ("doorclose", 25., 43.9)]
        events = {"final": 43.9}
        kept = {e: t for e, t in events.items() if e != "final"}
        self.assertEqual(dish_batch.partial(dict(event_s=kept), windows), ["dooropen", "doorclose"])
        self.assertEqual(dish_batch.partial(dict(event_s={"panel_rate": 30.}), windows), ["dooropen"])

    def test_wilson(self):
        self.assertEqual(dish_batch.wilson(20, 20), [.8389, 1.])
        lo, hi = dish_batch.wilson(10, 20)
        self.assertAlmostEqual(lo + hi, 1., places=3)


if __name__ == "__main__":
    unittest.main()
