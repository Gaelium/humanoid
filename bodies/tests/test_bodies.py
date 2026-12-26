"""Bodies: descriptors, models, solvers, refusals. Kinematics and model building only, no dynamics."""
from dataclasses import replace
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest import mock

import mujoco as mj
import numpy as np

import bodies
import control
from bodies import arms, model, own, planner, screen, serial
from fable import g7, hardware, kin, plan, program, skills, skills_bimanual, skills_furniture, world
from rig import g7 as rig
from robot import home_domain as domain, instruments, monitor, wrist_load

REFERENCE = "80cb11e66d48081e50468d9265a4aab632d773be2ed794cf3b92442225371261"   # before bodies/ existed, at 209df94
CASE = dict(g7.requests(blocks=(0,))[0], mode="M")
SERIAL = ((wrist_load.Plant, "ratio"), (wrist_load.Plant, "home"), (wrist_load, "flow"), (instruments, "gravity"))
BASES = {"published", "file", "derived", "reference", "estimated"}


def compiled(body, case=CASE):
    case = dict(case, **bodies.settings(body))
    return world.World(world.settings(case, domain.conditions(case)))


def sha(w):
    return hashlib.sha256(w.xml.encode()).hexdigest()


class Descriptors(unittest.TestCase):
    def test_every_field_has_a_basis_and_a_known_source(self):
        doc = json.loads((model.DATA / "bodies.json").read_text())
        self.assertEqual(set(doc["bodies"]), set(bodies.ROBOTS))
        for name, body in doc["bodies"].items():
            for key, field in body["fields"].items():
                with self.subTest(body=name, field=key):
                    self.assertIn(field["basis"], BASES)
                    self.assertIn(field["source"], doc["sources"])
                    self.assertIn("value", field)

    def test_every_body_says_what_flatters_it(self):
        """The design of this project too: a list for the rivals alone would favour it."""
        for name in bodies.ROBOTS:
            with self.subTest(body=name):
                told = model.SPEC[name]["flatters"]
                self.assertTrue(told)
                switches = {w.strip(".") for text in told if "Switch:" in text for w in text.split() if w.strip(".") in bodies.BODIES}
                self.assertEqual(switches, {v for v, of in bodies.VARIANTS.items() if of == name})
                self.assertTrue(any("200 Hz" in text or "outboard155 holds here" in text for text in told))
        self.assertGreaterEqual(len(model.SPEC["outboard155"]["flatters"]), 5)

    def test_numbers_in_the_lists_are_those_of_the_models(self):
        own, xle = (" ".join(model.SPEC[b]["flatters"]) for b in ("outboard155", "xlerobot"))
        d = compiled("outboard155").b.d
        for text in (f"{d.peak[0]} N, {d.peak[1]}, {d.peak[2]} and {d.wheel_peak} N m", f"{1e3 * d.play:.1f} mrad", f"{model.number('outboard155', 'mass_kg')} kg"):
            self.assertIn(text, own)
        f = lambda key: model.number("xlerobot", key)
        self.assertEqual((f"{serial.TORQUE:.1f}", f"{serial.TORQUE / f('rated_Nm'):.1f}"), ("1.8", "1.8"))
        for text in (f"{serial.TORQUE:.1f} N m", f"1.8 times the .{1e3 * f('rated_Nm'):.0f} N m", f"{f('stall_Nm'):.2f} N m", f"{f('speed_no_load'):.2f} rad/s",
                     f"up to .{100 * f('base_m_s'):.0f} m/s", f"{1e3 * f('arm_brake_kg'):.0f} g coil", f"{f('rate_hz')} times a second"):
            self.assertIn(text, xle)

    def test_the_licence_conflict_of_aharobot_is_on_record(self):
        aha, doc = model.SPEC["aharobot"], json.loads((model.DATA / "bodies.json").read_text())
        says = {x["name"]: x["says"] for x in aha["licence_by_repository"]}
        self.assertTrue(says["astra_description"].startswith("BSD") and "conflict" in says["astra_description"])
        for name in ("AstraArmController", "astra_controller"):
            self.assertEqual(says[name], "none stated")
            for key, source in doc["sources"].items():
                if f"/{name}/" in source["url"]:
                    self.assertEqual(source["licence"], "none stated", key)
        self.assertTrue(any("same licence" in x for x in aha["licence_duties"]))
        self.assertIn("make your modifications available under the same license", aha["licence"])
        self.assertTrue(all(x["link"].startswith("https://github.com/hilookas/") for x in aha["licence_by_repository"]))

    def test_aha_is_measured_and_none_of_its_files_is_here(self):
        aha, doc = model.SPEC["aharobot"], json.loads((model.DATA / "bodies.json").read_text())
        self.assertFalse(aha["commercial_use"])
        f = lambda k: aha["fields"][k]["value"]
        self.assertAlmostEqual(f("upper_m") + f("fore_m") + f("own_hand_m")[0], f("reach_m"), delta=.01)       # published, measured
        for key in ("upper_m", "fore_m", "shoulder_half_m", "shoulder_x_m", "lift_m", "track_m", "shoulder_range", "elbow_range"):
            field = aha["fields"][key]
            self.assertEqual(field["basis"], "file", key)
            self.assertIn(doc["sources"][field["source"]]["commit"], doc["sources"][field["source"]]["url"])
            near = np.abs(np.subtract(field["value"], field["guess"])) <= np.maximum(.01, .05 * np.abs(field["value"]))
            self.assertEqual(bool(near.all()), field["right"], key)
        root = model.DATA.parents[1]
        files = subprocess.run(["git", "ls-files", "bodies"], cwd=root, capture_output=True, text=True).stdout.split()
        self.assertFalse([p for p in files if Path(p).suffix.lower() in (".stl", ".urdf", ".xml", ".step", ".obj", ".dae")])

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
        for body in bodies.ROBOTS:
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
        for body in bodies.ROBOTS:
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
        for body in bodies.ROBOTS:
            with self.subTest(body=body), bodies.using(body):
                a, b = (compiled(body).arms[t] for t in "ab")
                turn = np.array([1, -1, -1, -1, 1, -1]) if body == "aharobot" else np.ones(6)       # its elbows only fold outward
                np.testing.assert_allclose(np.sort([a.lower, a.upper], axis=0), np.sort([turn * b.lower, turn * b.upper], axis=0))
                self.assertTrue((a.upper > a.lower).all())

    def test_a_number_can_be_changed_and_comes_back(self):
        with model.changed("aharobot", {"play_rad": .009}), bodies.using("aharobot"):
            self.assertEqual(compiled("aharobot").b.d.play, .009)
        self.assertEqual(model.number("aharobot", "play_rad"), .005)

    def test_one_inside_another(self):
        with bodies.using("xlerobot"):
            now = kin.inverse
            with bodies.using("xlerobot"):
                self.assertIs(kin.inverse, now)
            self.assertIs(kin.inverse, now)
            with self.assertRaises(RuntimeError), bodies.using("outboard155"):
                pass
        self.assertIsNot(kin.inverse, now)

    def test_masses(self):
        for body, want in (("aharobot", 51.), ("xlerobot", 12. - 2. * .113 + 2. * (.7587 - .310 + .030) + 6. * .055)):
            with self.subTest(body=body), bodies.using(body):
                m = compiled(body).m
                self.assertAlmostEqual(m.body_mass.sum() - m.body("article").mass[0], want, places=2)

    def test_arm_brakes_of_the_five_axis_robot_weigh_on_the_joints_before_them(self):
        """The coil at the elbow hangs on the shoulder, the one at the wrist on both. None of them can be touched."""
        with bodies.using("xlerobot"):
            with model.changed("xlerobot", {"arm_brake_kg": 0.}):
                without = compiled("xlerobot")
            w = compiled("xlerobot")
            kg, L1, L2 = (model.number("xlerobot", k) for k in ("arm_brake_kg", "upper_m", "fore_m"))
            torque = []
            for robot in (without, w):
                robot.set(*[np.zeros(6)] * 2)               # arms straight ahead and level
                robot.v.qvel[:] = 0.
                mj.mj_forward(robot.m, robot.v)
                torque.append(robot.v.qfrc_bias[[robot.m.joint("a" + s).dofadr[0] for s in ("pitch1", "pitch2", "pitch3")]])
            np.testing.assert_allclose(np.abs(torque[1] - torque[0]) / 9.81, (kg * L1 + kg * (L1 + L2), kg * L2, 0.), atol=1e-6)
            for tag in "ab":
                for n in range(3):
                    g = w.m.geom(f"{tag}brake{n}")
                    self.assertEqual((g.contype[0], g.conaffinity[0]), (0, 0))
        self.assertFalse([n for n in compiled("outboard155").names if "brake" in n])        # its own list says so

    def test_wheels_of_the_five_axis_robot_are_bus_servos(self):
        """Torque at a wheel over speed: the common loop inside, and never above the line from stall to the no-load speed."""
        f = lambda key: model.number("xlerobot", key)
        bearing = compiled("outboard155").m.joint("left").damping[0]
        with bodies.using("xlerobot"):
            w = compiled("xlerobot")
            m, v = w.m, mj.MjData(w.m)
            act, dof = m.actuator("left"), m.joint("left").dofadr[0]
            for speed in np.linspace(-1.2, 1.2, 9) * f("speed_no_load"):
                for goal in (-7., speed - .2, speed, speed + .2, 7.):
                    v.qvel[dof], v.ctrl[act.id] = speed, goal
                    mj.mj_forward(m, v)
                    torque = v.qfrc_actuator[dof] - (m.dof_damping[dof] - bearing) * speed
                    line = [f("stall_Nm") * (s - speed / f("speed_no_load")) for s in (-1., 1.)]
                    self.assertAlmostEqual(torque, np.clip(3.8 * (goal - speed), *line), places=6)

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
            from hardware.hand import mjcf, onrobot
        except ImportError:
            self.skipTest("hardware/hand is not merged here")
        for body in bodies.ROBOTS:
            with self.subTest(body=body), bodies.using(body, "cad_pair"):
                case = dict(CASE, **bodies.settings(body, "cad_pair"))
                m = world.World(world.settings(case, domain.conditions(case))).m
                for tag, hand in (("a", "slim"), ("b", "broad")):
                    self.assertAlmostEqual(m.geom(tag + "lpad").size[2], 5e-4 * mjcf.P.HANDS[hand].heel)
        with onrobot.installed(), bodies.using("aharobot"), self.assertRaises(ValueError):
            case = dict(CASE, design="aharobot", variant="hand_pair")
            world.World(world.settings(case, domain.conditions(case)))

    def test_solver_agrees_with_the_compiled_model(self):
        rng = np.random.default_rng(3)
        for body in bodies.ROBOTS:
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


def running(body, stepper, steps=60, case=dict(screen.order([0])[5], mode="M"), shake=None, **errors):
    """A robot of this body after ``steps`` steps of 5 ms along a plan. Call inside ``bodies.using(body)``. ``shake``(t) is added to the joint goals."""
    case = dict(case, **bodies.settings(body))
    prog = skills.make(case, domain.conditions(case)).plan()
    robot = rig.G7Robot(dict(prog.c, mode="E"), prog, stepper=rig.STEPPERS[stepper], **errors)
    player = control.make(prog, robot.spec, robot.kin)
    robot.enable()
    reading = robot.connect()
    for _ in range(steps):
        command = player.step(reading)
        if shake is not None:
            command = replace(command, q={t: command.q[t] + x for t, x in zip("ab", shake(reading.t))})
        reading = robot.step(command)
    return robot


def inside(point, corners):
    """Distance of a point to the nearest side of the convex hull of some points, negative outside."""
    c = np.asarray(corners, dtype=float)
    c = c[np.argsort(np.arctan2(*(c - c.mean(axis=0)).T[::-1]))]                # counterclockwise
    side = np.roll(c, -1, axis=0) - c
    x, y = (np.asarray(point) - c).T
    return float(((side[:, 0] * y - side[:, 1] * x) / np.linalg.norm(side, axis=1)).min())


class Dynamics(unittest.TestCase):
    def test_compiled_stepper_runs_on_every_body(self):
        """The same numbers as the Python code. A fall back to Python would only show as a slow batch."""
        for body in bodies.ROBOTS:
            with self.subTest(body=body), bodies.using(body):
                c, python = running(body, "c"), running(body, "python")
                self.assertEqual((c.stepper.name, python.stepper.name), ("c", "python"))
                for name in ("qpos", "qvel", "ctrl"):
                    self.assertEqual(getattr(c.v, name).tobytes(), getattr(python.v, name).tobytes(), name)
                self.assertEqual(c.mon.loads.tolist(), python.mon.loads.tolist())
                self.assertEqual((c.mon.margin, c.mon.static), (python.mon.margin, python.mon.static))

    def test_the_loop_of_xlerobot_holds_all_five_joints(self):
        """30 goals a second for the five moving joints of each arm and the wheels, the same bits in C and Python."""
        self.assertAlmostEqual(1. / own.PERIOD["xlerobot_30hz"], model.number("xlerobot", "rate_hz"))
        self.assertAlmostEqual(1. / own.PERIOD["aharobot_66hz"], model.number("aharobot", "rate_hz"), delta=.05)
        steppers, goals = dict(rig.STEPPERS), {}

        def watch(r, *_):
            goals[name].append(np.r_[r.v.ctrl[r.servo.ids[[1, 2, 7, 8]]], r.servo.wrist_target, r.v.ctrl[r.servo.wheel]])
        shake = lambda t: .02 * np.sin(20. * t + np.arange(12)).reshape(2, 6) * (np.arange(6) > 0)       # so that every joint has to move
        for body in ("xlerobot", "xlerobot_30hz"):
            with bodies.using(body):
                robots = []
                for stepper in ("c", "python"):
                    name = body, stepper
                    goals[name] = []
                    robots.append(running(body, stepper, 200, observers=[watch], shake=shake))
                    goals[name] = np.array(goals[name])
                self.assertEqual([r.stepper.name for r in robots], ["c", "python"])
                self.assertEqual(robots[0].v.qpos.tobytes(), robots[1].v.qpos.tobytes())
                self.assertEqual(goals[body, "c"].tobytes(), goals[body, "python"].tobytes())
        fast, slow = goals["xlerobot", "c"], goals["xlerobot_30hz", "c"]
        new = np.flatnonzero((np.diff(slow, axis=0) != 0).any(axis=1)) + 1
        self.assertLessEqual(set(new), {int(np.ceil(k / .15 - 1e-6)) for k in range(31)})       # the first step of 5 ms at or after k / 30 s
        self.assertEqual(set(np.diff(new)), {6, 7})
        moved = lambda x: (np.diff(x, axis=0) != 0).sum(axis=0)
        self.assertTrue((moved(fast)[:10] > 150).all() and (moved(slow)[:10] >= 25).all() and (moved(slow) <= 30).all(), (moved(fast), moved(slow)))
        self.assertEqual(dict(rig.STEPPERS), steppers)

    def test_a_body_with_its_makers_loop(self):
        """New goals every 15 ms instead of 5, less damping, the same bits in C and Python, and nothing left behind."""
        steppers, kd = dict(rig.STEPPERS), model.number("aharobot", "loop_kd")
        with bodies.using("aharobot"):
            common = running("aharobot", "c", 90)
        for body in ("aharobot_66hz", "aharobot_own"):
            with self.subTest(body=body), bodies.using(body):
                goals = []
                c, python = (running(body, k, 90, observers=[lambda r, *_: goals.append(r.v.ctrl[r.servo.ids[:3]].copy())])
                             for k in ("c", "python"))
                self.assertEqual(c.stepper.name, "c")
                self.assertEqual(c.v.qpos.tobytes(), python.v.qpos.tobytes())
                self.assertNotEqual(c.v.qpos.tobytes(), common.v.qpos.tobytes())
                goals = np.array(goals[:90])
                self.assertTrue((goals[::3] == goals[1::3]).all() and (goals[::3] == goals[2::3]).all())
                self.assertGreater(len(np.unique(goals[::3], axis=0)), 5)
                self.assertEqual(c.b.d.kd[1], 2.5 if body == "aharobot_own" else 18)
                self.assertEqual(c.mon.events, {})
        self.assertEqual((dict(rig.STEPPERS), model.number("aharobot", "loop_kd")), (steppers, kd))

    def test_joint_zero_errors_reach_every_hinge_and_no_slide(self):
        """rig/g7.py picks the rotary joints by slot number. Every true joint must end up off by its own error."""
        zero = np.where(np.arange(12) % 2, 1., -1.) * np.arange(1, 13) * 1e-3
        for body in bodies.ROBOTS:
            with self.subTest(body=body), bodies.using(body):
                plain, wrong = running(body, "c"), running(body, "c", zero=zero, play=.015)
                m, s = plain.m, plain.servo
                hinge = np.array([m.jnt_type[m.dof_jntid[k]] == mj.mjtJoint.mjJNT_HINGE for k in s.dof])
                np.testing.assert_array_equal(hinge, np.arange(12) % 6 != 0)
                off = wrong.v.qpos[s.q] - plain.v.qpos[s.q]
                np.testing.assert_allclose(off, np.where(hinge, -zero, 0.), atol=1.5e-4)
                np.testing.assert_array_equal(wrong.servo.play, np.where(hinge, .015, s.play))

    def test_tipping_is_judged_on_the_wheels_of_the_body(self):
        """Both margins against the polygon of the points where this body's wheels meet the floor."""
        rng = np.random.default_rng(3)
        for body in bodies.ROBOTS:
            with self.subTest(body=body), bodies.using(body):
                robot = running(body, "python", 100)
                m, v, mon, floor = robot.m, robot.v, robot.mon, robot.mon.floor
                base = v.body("base")
                turn = base.xmat.reshape(3, 3)
                points = np.array([p for p, g in zip(v.contact.pos, v.contact.geom) if floor in g and set(g) & mon.ground])
                points = ((points - base.xpos) @ turn)[:, :2]
                order = sorted(range(len(points)), key=lambda i: (points[i, 0] < 0, -points[i, 1]))
                points = points[order]                      # left and right wheel, then the caster or left and right caster
                self.assertEqual(len(points), len(mon.loads))
                self.assertGreater(mon.loads.min(), 0.)
                self.assertAlmostEqual(sum(mon.loads) / 9.81 / m.body_subtreemass[m.body("base").id], 1., delta=.05)
                for _ in range(20):
                    x, y = rng.uniform((-.4, -.3), (.3, .3))
                    v.subtree_com[m.body("base").id] = base.xpos + turn @ (x, y, .4)
                    self.assertAlmostEqual(monitor.chassis_metrics(v, robot.servo)[0], inside((x, y), points), delta=.002)
                    load = rng.uniform(1., 200., len(points))
                    mon.loads[:], mon.margin = load, 1.
                    with mock.patch.object(mon, "support_loads", lambda: load):
                        mon.sample(1., .05, ())
                    self.assertAlmostEqual(mon.margin, inside(load @ points / load.sum(), points), delta=.002)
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
            enc = robot.v.qpos[robot.servo.q].copy()
            robot.v.qvel[:] = 0.
            mj.mj_forward(robot.m, robot.v)
            np.testing.assert_allclose(serial.gravity(robot.b.d, enc), robot.v.qfrc_bias[robot.servo.dof], atol=.02)
            q = prog.q[0] + [0., .2, .6, -.4, .3, 0.]           # no lift: a height change comes from the arm
            up, ok = robot.kin["a"].nudge(q, (0., 0., .004))
            self.assertTrue(ok and up[0] == 0.)
            np.testing.assert_allclose(robot.kin["a"].fk(up)[0] - robot.kin["a"].fk(q)[0], (0., 0., .004), atol=1e-6)
        self.assertEqual(before, [vars(where)[name] for where, name in SERIAL])


class Base(unittest.TestCase):
    def test_no_plan_turns_the_base_and_none_is_faster_than_its_wheels(self):
        """A program has one number for the base, its x. XLeRobot's may not ask more than its wheel servos can give."""
        f = lambda key: model.number("xlerobot", key)
        self.assertAlmostEqual(f("base_m_s"), f("speed_use") * f("speed_no_load") * f("wheel_radius_m"), places=4)
        cases = {c["task"]: c for c in screen.order([0])[:15]}
        for body in ("aharobot", "xlerobot"):
            with self.subTest(body=body), bodies.using(body):
                case = dict(cases["block"], mode="M", **bodies.settings(body))
                prog = skills.make(case, domain.conditions(case)).plan()
                at = [prog.at(t) for t in np.arange(0., prog.duration, .005)]
                self.assertTrue(all(np.ndim(x[2]) == 0 for x in at))
                top = max(abs(x[3]) for x in at)
                self.assertGreater(top, .10)
                self.assertLessEqual(top, f("base_m_s") if body == "xlerobot" else .31)
                if body == "xlerobot":
                    pair = skills_bimanual.PairProgram(prog.c, prog.arms, prog.velocity, prog.q)
                    seg = pair.carry("Carry", .4, {}, np.zeros(6), np.zeros(6), base=.2)
                    door = skills_furniture.Motion(prog.c, prog.arms, prog.velocity, prog.q)
                    turn = door.swing("Open", .4, "a", (.5, .1, .9), 0., 1, base=.2)
                    for s in (seg, turn):
                        self.assertGreaterEqual(s.t1 - s.t0, 1.875 * .2 / f("base_m_s"))
        self.assertGreater(1.875 * .2 / .31, 1.)
        self.assertEqual(program.Program.add.__name__, "add")                   # put back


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
        self.assertEqual([r["refusal"] for r in out["rows"]], ["payload_over_limit", "pose_unreachable"])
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

    def test_five_axes_look_for_a_posture_that_the_joints_can_hold(self):
        """Found on 26 December 2026: the search took the first clear motion and only then asked for its torque."""
        from score import controllers, sets
        request = sets.request("dev150", 134)                   # a brush
        with bodies.using("xlerobot"):
            case = controllers.brief(request, bodies.settings("xlerobot"))
            prog, refusal, detail = planner.plan_case(case, request["room"])
            with planner.ignoring():
                skill, first, _ = planner.search(case, request["room"])
            self.assertGreater(planner.holding(skill.w, first)["ratio"], 1.)
        self.assertIsNone(refusal)
        self.assertLessEqual(detail["load"]["ratio"], 1.)
        self.assertEqual(planner.LOAD["most"], 1.)

    def test_a_tilted_hand_keeps_its_pads_along_the_bar_of_a_drawer(self):
        for yaw in (-.3, 0., .3):
            for pitch in planner.TILTS:
                axes = kin.hand_axes(np.array([0., 0., 0., yaw, pitch, .5 * np.pi + planner.turned(yaw, pitch)]))
                self.assertAlmostEqual(axes[1, 1], 0., places=9)         # the jaws close across the bar, which lies along y

    def test_the_light_xlerobot_weighs_what_its_makers_say(self):
        with bodies.using("xlerobot"):
            common = compiled("xlerobot")
        with bodies.using("xlerobot_light"):
            light = compiled("xlerobot_light")
        self.assertIsNone(model.number("xlerobot", "hand_kg"))
        hand = lambda w: sum(float(w.m.body_mass[w.m.body("a" + k).id]) for k in ("wrist", "rotor", "lfinger", "rfinger"))
        self.assertAlmostEqual(hand(light), model.number("xlerobot", "stock_hand_kg"), places=6)
        self.assertAlmostEqual(light.b.d.mass, 12., places=6)
        self.assertAlmostEqual(float(light.m.body_mass.sum() - light.m.body("article").mass[0]), 12., places=6)
        np.testing.assert_array_equal(light.m.geom_size, common.m.geom_size)

    def test_a_weight_the_drives_cannot_hold_is_refused(self):
        out = screen.one(dict(body="xlerobot", blocks=[0], start=12, count=1))["rows"][0]           # a sink
        self.assertEqual(out["refusal"], "payload_over_limit")
        load = out["detail"]["load"]
        self.assertGreater(load["ratio"], 1.)
        self.assertLess(load["hand_max_kg"], load["hand_kg"])
        self.assertEqual((load["limit_Nm"], load["limit_over_rated"]), (1.8, 1.83))        # every ratio says what it counts against


if __name__ == "__main__":
    unittest.main()
