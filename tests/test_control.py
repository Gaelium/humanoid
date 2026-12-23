"""Package 3: the parts of the closed-loop controller, with as little physics as possible."""
import copy
import importlib.util
from dataclasses import replace
from types import SimpleNamespace
import unittest

import mujoco as mj
import numpy as np

import control
from control import clear, feel, look, run, sim, sprung
from fable import hardware
from rig import api, g7, play


def spoon():
    case = run.request(dict(task="spoon", cell="same", block="homesone", index=16))
    prog, _ = run.plan(case)
    prog.c = dict(prog.c, mode="E")
    return case, prog


def short(prog):
    """The same machine and room with a program of 2.8 s in which nothing moves."""
    from fable.program import Program
    out = Program(prog.c, prog.arms, prog.velocity, prog.at(0.)[1], primary="a")
    for name in ("Stand by", "Enter", "Grip", "Lift", "Place", "Release", "Settle"):
        out.add(name, .4, grip="a" if name in ("Grip", "Lift", "Place") else "")
    return out.finish()


class Arm(api.Kinematics):
    """Two pitch joints and a wrist that keeps the hand pointing down, 0.25 m links: no lift, no wrist cell."""

    def fk(self, q, base_x=0.):
        x = .25 * np.cos(q[0]) + .25 * np.cos(q[0] + q[1])
        z = .25 * np.sin(q[0]) + .25 * np.sin(q[0] + q[1]) - .15
        return np.array([x, 0., z]), np.array([[0., 0., 1.], [0., 1., 0.], [-1., 0., 0.]])

    def ik(self, p, R, near, base_x=0.):
        q = np.array(near, dtype=float)
        for _ in range(20):
            e = (np.asarray(p) - self.fk(q)[0])[[0, 2]]
            J = np.array([(self.fk(q + d)[0] - self.fk(q - d)[0])[[0, 2]] / 2e-5 for d in 1e-5 * np.eye(3)[:2]]).T
            q[:2] += np.linalg.solve(J, e)
        q[2] = -np.pi / 2 - q[0] - q[1]
        return q, True, 1.


class Bench:
    """Quasi-static arm pressed on a table: coarse, noisy, late joint loads with friction and gravity."""

    def __init__(self, table, noise=.02, step=.01, delay=2, seed=0):
        self.kin, self.table, self.noise, self.step, self.delay = {"a": Arm()}, table, noise, step, delay
        joints = tuple(api.Joint(n, "elbow", "rad", -3., 3., 2., 2.9, True) for n in ("shoulder", "elbow", "wrist"))
        self.spec = api.RobotSpec("bench", "mock", {"a": joints}, {"a": api.Jaw(.05, 20., .05)}, .025, .2)
        self.rng = np.random.default_rng(seed)
        self.q = self.late = None
        self.peak = 0.

    def read(self, goal, t):
        # The table stops the tip; what is left of the command is force through 12 N/mm of arm stiffness.
        p, R = self.kin["a"].fk(goal)
        tip = p[2] - feel.lowest(R)
        force = max(0., self.table - tip) * 12e3
        self.peak = max(self.peak, force)
        q = goal if force == 0. else self.kin["a"].ik(p + (0., 0., self.table - tip), R, goal)[0]
        J = np.array([(self.kin["a"].fk(q + d)[0][2] - self.kin["a"].fk(q - d)[0][2]) / 2e-5 for d in 1e-5 * np.eye(3)])
        moving = 0. if self.q is None else np.sign(q - self.q)
        load = (np.array([4., 2., .3]) * np.cos(q) * .25 - J * force) / 2.9 + .06 * moving
        load = np.rint((load + self.noise * self.rng.normal(size=3)) / self.step) * self.step
        self.q = q
        now = (q.copy(), load)
        self.late = (self.late or [now] * self.delay) + [now]
        q, load = self.late.pop(0)
        return api.Reading(t=t, age=.025 * self.delay, fresh=True, q={"a": q}, load={"a": load}, jaw={"a": .03},
                           jaw_load={"a": 0.}, wrist_N={"a": None})


class Fake:
    """The part of core.Controller that ``feel.touch`` uses."""

    def __init__(self, bench, q):
        self.kin, self.spec, self.step_s = bench.kin, bench.spec, bench.spec.period_s
        self.trim = {"a": np.zeros(4)}
        self.plain = SimpleNamespace(q={"a": q})

    def height(self, tag, q):
        return float(self.kin[tag].fk(q)[0][2])

    def wait(self, label):
        return self.kin["a"].nudge(self.plain.q["a"], self.trim["a"][:3])[0]


class Feel(unittest.TestCase):
    def test_joint_load_alone(self):
        s = feel.Settings(source="load", speed=.003, count=2, tare=(.25, .75), least=2.)
        worst = 0.
        for seed, low in enumerate((-5e-3, -2e-3, 0., 2e-3, 4e-3)):
            bench = Bench(table=low, seed=seed)
            q, _, _ = bench.kin["a"].ik((.36, 0., .029), None, np.array([1.2, -1.6, 0.]))   # tips on the believed table, z = 0
            ctl, log = Fake(bench, q), {}
            steps, found = feel.touch(ctl, "a", s, s.hover, -s.depth, log), None
            try:
                goal = next(steps)
                for i in range(1000):
                    ctl.reading = bench.read(goal, i * .025)
                    goal = next(steps)
            except StopIteration as stop:
                found = stop.value
            self.assertIsNotNone(found, log)
            worst = max(worst, abs(found - low))
            self.assertLess(bench.peak, 12.)
        self.assertLess(worst, 5e-4)

    def test_needs_a_cell(self):
        bench = Bench(0.)
        with self.assertRaises(ValueError):
            feel.Force("axial", bench.spec, bench.kin, "a")


class Clock(unittest.TestCase):
    def test_same_robot_until_a_part_asks_for_time(self):
        _, prog = spoon()
        states = []
        for robot in (g7.G7Robot(prog.c, prog), sim.Robot(prog.c, prog)):
            ctl = play.HookPlayer(prog, robot.spec, robot.kin)
            reading = robot.connect()
            robot.enable()
            for _ in range(300):
                reading = robot.step(ctl.step(reading))
            states.append(np.r_[robot.v.qpos, robot.v.qvel])
        np.testing.assert_array_equal(*states)

    def test_windows_wait_with_the_program(self):
        _, prog = spoon()
        robot = sim.Robot(prog.c, prog)
        ctl = control.make(prog, robot.spec, robot.kin, feel=True)
        self.assertTrue(ctl.log["feel"]["on"])
        grip = robot.task.grip
        reading = robot.connect()
        robot.enable()
        c = ctl.step(reading)
        robot.step(c)
        for _ in range(20):
            robot.step(ctl.wait("Feel"))
        self.assertAlmostEqual(robot.task.grip, grip + .1)
        self.assertAlmostEqual(robot.task.stop, prog.duration + .1)
        self.assertNotIn("schedule", robot.mon.events)
        robot.step(api.Command(t=0., q=c.q, jaw=c.jaw, base=c.base, phase="Lift"))
        self.assertIn("schedule", robot.mon.events)

    def test_second_attempt_gets_new_windows_and_keeps_the_first_place(self):
        _, prog = spoon()
        prog = short(prog)
        robot = sim.Robot(prog.c, prog)
        ctl = play.Player(prog, robot.spec, robot.kin)
        reading = robot.connect()
        robot.enable()
        commands = [ctl.step(reading) for _ in range(ctl.ticks)]
        cut = round(prog.path.t[3] / .005)          # end of "Grip"
        origin = robot.task.origin.copy()
        for c in commands[:cut]:
            robot.step(c)
        first = robot.task
        for _ in range(50):
            robot.step(replace(commands[cut - 1], phase="+Back off"))
        for c in commands[round(prog.path.t[2] / .005):]:
            robot.step(c)
        self.assertIsNot(robot.task, first)
        self.assertEqual(robot.attempts, 2)
        np.testing.assert_array_equal(robot.task.origin, origin)
        self.assertAlmostEqual(robot.task.grip, prog.path.t[3] + .25)
        self.assertAlmostEqual(robot.task.stop, robot.i * robot.dt)
        self.assertNotIn("schedule", robot.mon.events)
        self.assertEqual(robot.score()["metrics"]["attempts"], 2)


class Sprung(unittest.TestCase):
    def test_same_mass_and_named_geoms(self):
        _, prog = spoon()
        full, names = [], []
        for variant in (None, "sprung"):
            _, m, v, _, _ = hardware.build(dict(prog.c, **({"variant": variant} if variant else {})), prog)
            M = np.zeros((m.nv, m.nv))
            mj.mj_fullM(m, M, v.qM)
            dof = [m.joint(t + k).dofadr[0] for t in "ab" for k in ("lift", "shoulder", "elbow", "yaw", "pitch", "roll", "l", "r")]
            full.append(M[np.ix_(dof, dof)])
            names.append({m.geom(i).name for i in range(m.ngeom)})
        np.testing.assert_allclose(full[1], full[0], atol=1e-9)
        self.assertEqual(*names)
        give = m.joint("algive")
        self.assertAlmostEqual(give.stiffness[0] * sprung.TRAVEL, 4.2)      # N per finger at the inner stop
        np.testing.assert_allclose(give.range, (-sprung.TRAVEL, 0.))


class Look(unittest.TestCase):
    def test_camera_reports_the_offset_late_and_the_wall_holds(self):
        _, prog = spoon()
        prog.c = dict(prog.c, mode="A")
        world = copy.deepcopy(prog.c["room"])
        world["y"] += .010
        lens = dict(noise=0., turn=0., mount=0., loss=0., far=9.)
        robot = control.robot(prog, dict(look=True), lens=lens, world=world)
        ctl = control.make(prog, robot.spec, robot.kin, look=True)
        self.assertFalse(any(x is robot or x is robot.v for x in vars(ctl).values()))
        reading, seen = robot.connect(), []
        robot.enable()
        for _ in range(40):
            if reading.look:
                seen.append(reading)
            reading = robot.step(ctl.step(reading))
        self.assertGreaterEqual(len(seen), 2)
        for r in seen:
            self.assertAlmostEqual(r.t - r.look.t, .050, places=6)
            error = r.look.pose[:3] - (world["x"] + world["drive"], prog.c["room"]["y"], world["z"])
            np.testing.assert_allclose(error, (0., .010, 0.), atol=.003)    # joint zeros are part of it


@unittest.skipUnless(importlib.util.find_spec("arm"), "package 4 is not merged here")
class OneArm(unittest.TestCase):
    def test_feels_the_table_from_joint_loads_on_the_mock_arm(self):
        from arm import setup, trial
        from control import arm
        box = []

        def wrap(c, a, b):
            box.append(arm.around(c, a.spec, a.kin, "spoon"))
            return box[0]
        test = dict(object="spoon", pick="P4", goal="P1", turn=90, size=None)
        row = trial.run(test, setup.mock_config("left", "parallel48"), dict(low_mm=3.), 62000001, wrap=wrap)
        self.assertTrue(row["delivered"], row["events"])
        self.assertAlmostEqual(box[0].log["touch_mm"], 3. - 1e3 * box[0].clear, delta=.6)
        self.assertLess(row["metrics"]["table_N"], 8.)


class Clear(unittest.TestCase):
    def test_list_is_public_and_separate(self):
        rows = clear.requests()
        self.assertEqual(len(rows), 45)
        self.assertEqual(len({r["seed"] for r in rows}), 45)
        self.assertTrue(all(12420000 <= r["seed"] < 12430000 and r["cell"] in ("room", "both") for r in rows))

    def test_first_program_runs_before_the_clock_and_a_tipped_canister_fails(self):
        case = run.request(clear.requests()[0])
        room = clear.domain.conditions(dict(case, mode="M"))
        _, prog = spoon()
        prog = short(prog)
        prog.c = dict(prog.c, room=room, mode="A")
        at, places = clear.spots(room, 1, clear.goal_pose(room)[0])
        info = dict(canister=1, start=at.tolist(), spot=places[0].tolist(),
                    believed=np.array([room["x"] + room["drive"], room["y"]]))
        robot = control.robot(prog, clear=info)
        ctl = control.make(prog, robot.spec, robot.kin, clear=short(prog))
        fixed = {robot.m.geom(i).name for i in range(robot.m.ngeom)}
        self.assertEqual({"neighbor0", "neighbor1"} & fixed, {"neighbor0"})
        self.assertAlmostEqual(float(robot.m.body("canister").mass[0]), clear.MASS)
        reading = robot.connect()
        robot.enable()
        for _ in range(60):
            command = ctl.step(reading)
            self.assertTrue(command.phase.startswith("+Clear"))
            reading = robot.step(command)
        self.assertLess(robot.tilt(), .1)
        self.assertLess(np.linalg.norm(robot.can.xpos[:2] - at), .001)
        robot.v.joint("canister").qpos[3:] = (.7071, .7071, 0., 0.)
        mj.mj_kinematics(robot.m, robot.v)
        self.assertIn("canister", robot.score()["events"])


if __name__ == "__main__":
    unittest.main()
