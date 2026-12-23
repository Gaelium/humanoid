"""Bodies: descriptors, models, solvers, refusals. Kinematics and model building only, no dynamics."""
import hashlib
import json
from pathlib import Path
import tempfile
import unittest

import mujoco as mj
import numpy as np

import bodies
import control
from bodies import arms, model, planner, screen, serial
from fable import g7, hardware, kin, plan, skills, world
from rig import g7 as rig, play
from robot import home_domain as domain, instruments, wrist_load

REFERENCE = "80cb11e66d48081e50468d9265a4aab632d773be2ed794cf3b92442225371261"   # before bodies/ existed, at 209df94
CASE = dict(g7.requests(blocks=(0,))[0], mode="M")
SERIAL = ((wrist_load.Plant, "ratio"), (wrist_load.Plant, "home"), (wrist_load, "flow"), (instruments, "gravity"),
          (rig, "ROLES"), (rig.G7Robot, "_raw"), (rig.G7Kinematics, "nudge"), (play.HookPlayer, "adjust"))
BASES = {"published", "file", "derived", "reference", "estimated"}


def compiled(body, case=CASE):
    case = dict(case, **bodies.settings(body))
    return world.World(world.settings(case, domain.conditions(case)))


def sha(w):
    return hashlib.sha256(w.xml.encode()).hexdigest()


class Descriptors(unittest.TestCase):
    def test_every_field_has_a_basis_and_a_known_source(self):
        doc = json.loads((model.DATA / "bodies.json").read_text())
        self.assertEqual(set(doc["bodies"]), set(bodies.BODIES))
        for name, body in doc["bodies"].items():
            for key, field in body["fields"].items():
                with self.subTest(body=name, field=key):
                    self.assertIn(field["basis"], BASES)
                    self.assertIn(field["source"], doc["sources"])
                    self.assertIn("value", field)

    def test_aha_takes_nothing_from_a_file(self):
        aha = model.SPEC["aharobot"]
        self.assertFalse(aha["commercial_use"])
        self.assertNotIn("file", {f["basis"] for f in aha["fields"].values()})
        for key in ("upper_m", "fore_m", "shoulder_half_m", "track_m"):
            self.assertEqual(aha["fields"][key]["basis"], "estimated")
        f = lambda k: aha["fields"][k]["value"]
        self.assertAlmostEqual(f("upper_m") + f("fore_m") + f("hand_m"), f("reach_m"))
        self.assertAlmostEqual(f("lift_m")[1] - f("lift_m")[0], f("lift_travel_m"))

    def test_unknown_names(self):
        for args in (("nobody",), ("outboard155", "nohand")):
            with self.assertRaises(ValueError):
                bodies.settings(*args)
        with self.assertRaises(ValueError), bodies.using("nobody"):
            pass


class Hands(unittest.TestCase):
    def test_the_sprung_hand_of_package_3(self):
        self.assertEqual(bodies.HANDS["sprung"], {"variant": "sprung"})
        try:
            from control import sprung
        except ImportError:
            self.skipTest("control/sprung.py is not merged here")
        for body in bodies.BODIES:
            with self.subTest(body=body), bodies.using(body, "sprung"):
                m = compiled(body, dict(CASE, **bodies.settings(body, "sprung"))).m
                self.assertAlmostEqual(m.joint("algive").range[0], -sprung.TRAVEL)


class Models(unittest.TestCase):
    def test_reference_is_untouched(self):
        self.assertEqual(bodies.settings(), {})
        self.assertEqual(sha(compiled("outboard155")), REFERENCE)
        with bodies.using("outboard155"):
            self.assertIs(hardware.build, model.ORIGINAL)
            self.assertEqual(sha(compiled("outboard155")), REFERENCE)
        before = (kin.Arm, kin.inverse, kin.forward, kin.elbow, kin.AXES, hardware.build, skills.PickPlace, plan.WEIGHT.copy())
        for body in bodies.BODIES:
            with self.assertRaises(RuntimeError), bodies.using(body):
                raise RuntimeError
        after = (kin.Arm, kin.inverse, kin.forward, kin.elbow, kin.AXES, hardware.build, skills.PickPlace, plan.WEIGHT)
        for a, b in zip(before[:-1], after[:-1]):
            self.assertIs(a, b)
        np.testing.assert_array_equal(before[-1], after[-1])
        self.assertEqual(sha(compiled("outboard155")), REFERENCE)

    def test_a_body_without_its_context_stops(self):
        for body in ("outboard155_flat", "aharobot", "xlerobot"):
            with self.subTest(body=body), self.assertRaises((KeyError, ValueError)):
                compiled(body)

    def test_flat_forearm_moves_mass_and_inertia(self):
        ref = compiled("outboard155").m
        with bodies.using("outboard155_flat"):
            new = compiled("outboard155_flat").m
        old_kg, old_I = model.beam(30, 30, 2, .365)
        kg, inertia = model.beam(*model.number("outboard155_flat", "beam_mm"), .365)
        self.assertGreater(inertia, old_I)                      # not softer in the vertical plane
        for tag in "ab":
            a, b = ref.body(tag + "fore"), new.body(tag + "fore")
            self.assertAlmostEqual(b.mass[0] - a.mass[0], kg - old_kg - .07 * (1. - .094 / .12), places=6)
            self.assertLess(b.ipos[2], a.ipos[2] - .01)         # the beam came down, and its mass with it
            self.assertFalse(np.allclose(a.inertia, b.inertia, rtol=.02))
        self.assertAlmostEqual(new.body_mass.sum() - ref.body_mass.sum(), 2. * (new.body("afore").mass[0] - ref.body("afore").mass[0]))

    def test_both_arms_are_alike(self):
        for body in bodies.BODIES:
            with self.subTest(body=body), bodies.using(body):
                a, b = (compiled(body).arms[t] for t in "ab")
                np.testing.assert_allclose(a.lower, b.lower)
                np.testing.assert_allclose(a.upper, b.upper)
                self.assertTrue((a.upper > a.lower).all())

    def test_a_guess_can_be_changed_and_comes_back(self):
        with model.changed("aharobot", {"shoulder_half_m": .21}), bodies.using("aharobot"):
            self.assertEqual(compiled("aharobot").arms["a"].shoulder, .21)
        self.assertEqual(model.number("aharobot", "shoulder_half_m"), .18)

    def test_one_inside_another(self):
        with bodies.using("xlerobot"):
            now = kin.inverse
            with bodies.using("xlerobot"):
                self.assertIs(kin.inverse, now)
            self.assertIs(kin.inverse, now)
            with self.assertRaises(RuntimeError), bodies.using("outboard155"):
                pass
        self.assertIsNot(kin.inverse, now)

    def test_compiled_stepper_runs_on_every_body(self):
        """A step of each body in C. A fall back to Python would only show as a slow batch."""
        case = dict(screen.order([0])[5], mode="M")
        for body in bodies.BODIES:
            with self.subTest(body=body), bodies.using(body):
                mine = dict(case, **bodies.settings(body))
                prog = skills.make(mine, domain.conditions(mine)).plan()
                robot = rig.G7Robot(dict(prog.c, mode="E"), prog, stepper=rig.STEPPERS["c"])
                player = control.make(prog, robot.spec, robot.kin)
                robot.enable()
                reading = robot.connect()
                for _ in range(60):
                    reading = robot.step(player.step(reading))
                self.assertEqual(robot.stepper.name, "c")

    def test_masses(self):
        for body, want in (("aharobot", 51.), ("xlerobot", 12. - 2. * .113 + 2. * (.7587 - .310 + .030))):
            with self.subTest(body=body), bodies.using(body):
                m = compiled(body).m
                self.assertAlmostEqual(m.body_mass.sum() - m.body("article").mass[0], want, places=2)

    def test_five_axis_hand_loses_only_the_roll_housing(self):
        jaws = lambda m, t: {n: m.body(t + n).mass[0] for n in ("lfinger", "rfinger")}
        ref = compiled("outboard155").m
        with bodies.using("xlerobot"):
            new = compiled("xlerobot").m
        for tag in "ab":
            self.assertEqual(jaws(ref, tag), jaws(new, tag))
            self.assertAlmostEqual(ref.body(tag + "wrist").mass[0] - new.body(tag + "wrist").mass[0], .310 - .030, places=6)

    def test_hands_of_package_5_stay_on_every_body(self):
        try:
            from hardware.hand import mjcf
        except ImportError:
            self.skipTest("hardware/hand is not merged here")
        for body in bodies.BODIES:
            with self.subTest(body=body), bodies.using(body, "cad_pair"):
                case = dict(CASE, **bodies.settings(body, "cad_pair"))
                m = world.World(world.settings(case, domain.conditions(case))).m
                for tag, hand in (("a", "slim"), ("b", "broad")):
                    self.assertAlmostEqual(m.geom(tag + "lpad").size[2], 5e-4 * mjcf.P.HANDS[hand].heel)
        with mjcf.installed(), bodies.using("aharobot"), self.assertRaises(ValueError):
            case = dict(CASE, design="aharobot", variant="hand_pair")
            world.World(world.settings(case, domain.conditions(case)))

    def test_solver_agrees_with_the_compiled_model(self):
        rng = np.random.default_rng(3)
        for body in bodies.BODIES:
            with bodies.using(body):
                w = compiled(body)
                for n, tag in enumerate("ab"):
                    arm = w.arms[tag]
                    for _ in range(40):
                        q = rng.uniform(arm.lower, arm.upper)
                        pair = [None, None]
                        pair[n] = q
                        w.set(*pair, (.2, 0., 0.))
                        p, R = w.tcp(tag)
                        pose = kin.forward(arm, q, (.2, 0., 0.))
                        np.testing.assert_allclose(pose[:3], p, atol=2e-6)
                        np.testing.assert_allclose(kin.hand_axes(pose), R, atol=1e-9)


class Solvers(unittest.TestCase):
    def both(self, arm, pose, base):
        return [kin.inverse(arm, pose, base, k) for k in (1, -1)]

    def test_round_trip(self):
        rng = np.random.default_rng(4)
        for body in ("aharobot", "xlerobot"):
            with bodies.using(body):
                arm = compiled(body).arms["b"]
                for _ in range(200):
                    q = rng.uniform(arm.lower, arm.upper)
                    pose = kin.forward(arm, q, (.3, .1, .2))
                    if body == "xlerobot" and np.hypot(*(kin.to_base(pose, (.3, .1, .2))[:2] - (arm.x0, -arm.shoulder))) < .02 + arm.step:
                        continue                                # behind or over the pan axis: the solver works in front
                    if body == "xlerobot" and abs(kin.wrap(np.arctan2(*(kin.to_base(pose, (.3, .1, .2))[1::-1] - (-arm.shoulder, arm.x0))) - q[1])) > 1.5:
                        continue
                    good = [s for s, margin in self.both(arm, pose, (.3, .1, .2)) if margin >= -1e-9]
                    self.assertTrue(good)
                    gap = min(np.abs(kin.forward(arm, s, (.3, .1, .2))[:3] - pose[:3]).max() for s in good)
                    self.assertLess(gap, 1e-9)

    def test_five_axes_against_the_published_file(self):
        doc = json.loads((model.DATA / "xle_reference.json").read_text())
        f = lambda key: model.number("xlerobot", key)
        self.assertEqual(len(doc["rows"]), 40)
        for r in doc["rows"]:
            side = 1 if r["shoulder"][1] > 0. else -1
            arm = arms.Serial5(side, f("upper_m"), f("pan_half_m"), f("pan_x_m"), f("roll_x_m"), np.full(6, -9.), np.full(6, 9.),
                               f("fore_m"), f("pan_z_m") + f("rise_m"), f("step_m"))
            q = np.array([0., *r["ours"], 0.])
            pose = arms.forward(arm, q)
            np.testing.assert_allclose(pose[:3], r["roll"], atol=2e-5)
            np.testing.assert_allclose(arms.elbow(arm, q), r["elbow"], atol=2e-5)
            np.testing.assert_allclose(kin.hand_axes(pose)[:, 0], r["axis"], atol=2e-4)

    def test_reasons(self):
        with bodies.using("xlerobot"):
            arm = compiled("xlerobot").arms["a"]
            level = lambda x, y, z, off: np.array([x, y, z, arm.heading(x, y) + off, 0., 0.])
            self.assertIsNone(arms.why(arm, level(.55, .15, .95, 0.)))
            self.assertEqual(arms.why(arm, level(.55, .15, .95, .5)), "heading_unreachable")
            self.assertEqual(arms.why(arm, level(.95, .15, .95, 0.)), "pose_unreachable")
            self.assertEqual(arms.why(arm, level(.55, .15, .40, 0.)), "pose_unreachable")
            down = np.array([.45, .15, .75, 1.2, np.pi / 2, 0.])        # straight down, any heading: roll supplies it
            self.assertIsNone(arms.why(arm, down))
        ref = compiled("outboard155").arms["a"]
        self.assertIsNone(arms.why(ref, np.array([.70, .2, .9, .4, 0., 0.])))
        self.assertEqual(arms.why(ref, np.array([1.70, .2, .9, 0., 0., 0.])), "pose_unreachable")
        self.assertEqual(arms.why(ref, np.array([.70, .2, .05, 0., 0., 0.])), "joint_limit")


class Dynamics(unittest.TestCase):
    def test_controller_gravity_term_matches_the_masses(self):
        """Same residual as the reference body: nothing the lifts carry was forgotten."""
        rng = np.random.default_rng(5)
        for body in ("outboard155", "outboard155_flat", "aharobot"):
            with self.subTest(body=body), bodies.using(body):
                w = compiled(body)
                q = [rng.uniform(w.arms[t].lower, w.arms[t].upper) for t in "ab"]
                w.set(*q)
                mj.mj_forward(w.m, w.v)
                held = w.v.qfrc_bias[[w.m.joint(t + "lift").dofadr[0] for t in "ab"]] - 9.81 * w.b.d.counter_kg
                np.testing.assert_allclose(instruments.gravity(w.b.d, np.concatenate(q))[::6], held, atol=.41)


    def test_five_axis_robot_runs_behind_the_common_interface(self):
        """A quarter of a second of physics at rest, then the parts a controller relies on."""
        case = dict(screen.order([0])[5], mode="M", **bodies.settings("xlerobot"))
        before = [vars(where)[name] for where, name in SERIAL]
        with bodies.using("xlerobot"):
            prog = skills.make(case, domain.conditions(case)).plan()
            robot = rig.G7Robot(dict(prog.c, mode="E"), prog)
            self.assertEqual([j.role for j in robot.spec.arms["a"]], [j[1] for j in model.SPEC["xlerobot"]["joints"]])
            player = control.make(prog, robot.spec, robot.kin)
            robot.enable()
            reading = robot.connect()
            for _ in range(50):
                reading = robot.step(player.step(reading))
            self.assertEqual(robot.mon.events, {})
            goal = prog.at(robot.i * robot.dt)[1]
            for n, t in enumerate("ab"):
                self.assertLess(np.abs(reading.q[t] - goal[n]).max(), .02)
                self.assertAlmostEqual(serial.hand_pitch(goal[n]), kin.forward(prog.arms[t], goal[n])[4])
            enc = robot.v.qpos[robot.servo.q].copy()
            robot.v.qvel[:] = 0.
            mj.mj_forward(robot.m, robot.v)
            np.testing.assert_allclose(serial.gravity(robot.b.d, enc), robot.v.qfrc_bias[robot.servo.dof], atol=.02)
            q = prog.q[0] + [0., .2, .6, -.4, .3, 0.]           # no lift: a height change comes from the arm
            up, ok = robot.kin["a"].nudge(q, (0., 0., .004))
            self.assertTrue(ok and up[0] == 0.)
            np.testing.assert_allclose(robot.kin["a"].fk(up)[0] - robot.kin["a"].fk(q)[0], (0., 0., .004), atol=1e-6)
        self.assertEqual(before, [vars(where)[name] for where, name in SERIAL])


class Refusals(unittest.TestCase):
    def test_a_request_no_skill_covers(self):
        with bodies.using("xlerobot"):
            case = dict(CASE, **bodies.settings("xlerobot"))
            old, skills.make = skills.make, lambda *a, **k: None
            try:
                self.assertEqual(planner.plan_case(case, domain.conditions(case)), (None, "unsupported_task", {}))
            finally:
                skills.make = old

    def test_screen_returns_refusals_and_puts_everything_back(self):
        before = kin.inverse
        first = screen.order([0])
        self.assertEqual([c["task"] for c in first[:15]], list(screen.TASKS))
        self.assertEqual(len(first), 300)
        self.assertEqual({c["cell"] for c in first[:60]}, {"same", "item", "room", "both"})
        out = screen.one(dict(body="xlerobot", blocks=[0], start=7, count=2))         # a drawer and a cupboard
        self.assertEqual([r["refusal"] for r in out["rows"]], ["pose_unreachable"] * 2)
        self.assertIs(kin.inverse, before)
        out = screen.one(dict(body="outboard155", blocks=[0], start=0, count=1))
        self.assertEqual(out["planned"], 1)
        line = json.dumps(dict(batch="b", commit="c", status="done", record=out))
        t = screen.table([line])["outboard155/broad"]
        self.assertEqual((t["planned"], t["asked"], t["cannot"]), (1, 1, []))
        t = screen.table([line], hand_kg=100.)["outboard155/broad"]
        self.assertEqual((t["planned"], t["kinematic"], t["cannot"]), (0, 1, ["cup"]))
        with tempfile.TemporaryDirectory() as folder:
            doc = screen.save([line], .3, Path(folder))
            self.assertEqual(doc["batches"], {"b": dict(commit="c", jobs=1, done=1)})
            self.assertEqual(len((Path(folder) / "screen.csv").read_text().splitlines()), 2)

    def test_a_weight_the_drives_cannot_hold_is_refused(self):
        out = screen.one(dict(body="xlerobot", blocks=[0], start=12, count=1))["rows"][0]           # a sink
        self.assertEqual(out["refusal"], "payload_over_limit")
        load = out["detail"]["load"]
        self.assertGreater(load["ratio"], 1.)
        self.assertLess(load["hand_max_kg"], load["hand_kg"])


if __name__ == "__main__":
    unittest.main()
