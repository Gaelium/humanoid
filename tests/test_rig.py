"""The shared interface: records validate, the wall holds, and the simulated robot is the old one, bit for bit."""
import copy
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from fable import execute, g7
from rig import api, g7 as sim, legacy, play, record
from robot import home_domain as domain


def planned(task, cell, block=0):
    case = [r for r in g7.requests([task], [cell], [block])][0]
    room = domain.conditions(dict(case, mode="M"))
    prog = g7.skill_for(dict(case, mode="M"), room, {}).plan()
    prog.c = dict(prog.c, mode="E")
    return case, prog


def through_rig(prog, player=legacy.LegacyPlayer, **kw):
    prog = copy.deepcopy(prog)
    robot = sim.G7Robot(prog.c, prog, **kw)
    p = player(prog, robot.spec, robot.kin)
    p.robot = robot
    why = play.run(robot, p)
    return why, robot.score(), robot


class SameRobot(unittest.TestCase):
    def same(self, task, cell):
        _, prog = planned(task, cell)
        row = {}
        q = copy.deepcopy(prog)
        execute.run(q.c, q, row)
        why, mine, _ = through_rig(prog)
        self.assertEqual(why, "done")
        self.assertEqual(mine["metrics"]["final_sha256"], row["metrics"]["final_sha256"])
        self.assertEqual(json.dumps(g7.plain(mine["metrics"]), sort_keys=True), json.dumps(g7.plain(row["metrics"]), sort_keys=True))
        self.assertEqual((mine["outcome"], mine["events"], mine["event_s"]), (row["outcome"], row["events"], row["event_s"]))

    def test_one_arm(self):
        self.same("mug", "item")

    def test_two_arms_with_feedback(self):
        self.same("plate", "item")

    def test_injected_error_row(self):
        # error_test_runs.csv: mug, item, mid -> passed, 8.27279443 mm
        case, prog = planned("mug", "item")
        room, seed = prog.c["room"], case["seed"]
        angle = np.random.default_rng([seed, 777]).uniform(0, 2 * np.pi)
        world = copy.deepcopy(room)
        for k in ("x", "wall", "front"):
            world[k] += .005 * np.cos(angle)
        world["y"] += .005 * np.sin(angle)
        world["z"] += .003
        world["mu"] *= .7
        prog.c = dict(prog.c, mode="A")
        zero = np.random.default_rng([seed, 4242]).uniform(-1., 1., 12) * .005
        _, row, _ = through_rig(prog, world=world, zero=zero, play=.015, held=False)      # the start those rows had
        self.assertEqual(row["events"], [])
        self.assertAlmostEqual(row["metrics"]["end_mm"], 8.272794, places=5)


class Wall(unittest.TestCase):
    def test_readings_are_copies_and_limits_hold(self):
        _, prog = planned("mug", "item")
        robot = sim.G7Robot(prog.c, prog, seed=3)
        reading = robot.connect()
        inside = [robot.v.qpos, robot.v.qvel, robot.v.actuator_force, robot.v.sensordata, robot.servo.sensor.zero]
        for group in (reading.q, reading.load):
            for x in group.values():
                self.assertFalse(any(np.shares_memory(x, y) for y in inside))
        self.assertTrue(np.isnan(reading.load["a"][:3]).all() and np.isfinite(reading.load["a"][3:]).all())
        with self.assertRaises(api.Stopped):
            robot.step(None)                        # not enabled
        robot.stop("owner_key")
        with self.assertRaises(api.Stopped):
            robot.enable()                          # latched until clear()
        self.assertIsNone(api.limit_problem(robot.spec, {t: np.array([(j.lower + j.upper) / 2 for j in a]) for t, a in robot.spec.arms.items()}))
        self.assertIn("elbow", api.limit_problem(robot.spec, {t: np.array([.5, 0., 9., 0., 0., 0.]) for t in "ab"}))

    def test_kinematics_round_trip(self):
        _, prog = planned("mug", "item")
        robot = sim.G7Robot(prog.c, prog)
        rng = np.random.default_rng(1)
        for tag, k in robot.kin.items():
            for _ in range(200):
                q = np.array([rng.uniform(.6, 1.2), rng.uniform(-.6, .6), rng.uniform(.3, 1.6) * rng.choice([-1, 1]),
                              rng.uniform(-1., 1.), rng.choice([np.pi / 2, rng.uniform(-.4, 1.4)]), rng.uniform(-1., 1.)])
                p, R = k.fk(q)
                back, ok, _ = k.ik(p, R, q)
                self.assertTrue(ok)
                p2, R2 = k.fk(back)
                self.assertLess(np.abs(p2 - p).max() + np.abs(R2 - R).max(), 1e-7)
                low, ok = k.nudge(q, (.002, -.001, -.003))
                self.assertTrue(ok)
                np.testing.assert_allclose(k.fk(low)[0] - p, (.002, -.001, -.003), atol=1e-7)


class Records(unittest.TestCase):
    good = dict(format="run/1", source="sim", request=dict(set="dev150", index=0, task="mug", cell="item", familiar=True),
                controller="known", options={}, body="outboard155", hand="broad", stepper="python",
                condition=dict(name="none", pos_mm=0, low_mm=0, zero_mrad=0, play_mrad=0, mu_scale=1), executed=True,
                delivered_with_touch=True, delivered=True, strict=False, cause="none", refusal=None, events=["park"], event_s={"park": 1.}, metrics={},
                hashes={}, plan_s=1, sim_s=2., duration_s=3.)

    def test_check(self):
        record.check(self.good)
        for bad in (dict(strict=True), dict(cause="gripping"), dict(delivered_with_touch=False), dict(delivered_with_touch=None),
                    dict(executed=False), dict(cause="bad"), dict(request={}), dict(events=None)):
            with self.assertRaises(ValueError):
                record.check(dict(self.good, **bad))
        failed = dict(delivered_with_touch=False, delivered=False, cause="refusing")
        record.check(dict(self.good, executed=False, refusal="no_path", **failed))
        record.check(dict(self.good, delivered_with_touch=False, cause="reaching"))     # touched too hard: the headline alone fails
        record.check(dict(self.good, delivered=False))                                  # felt for the table: only the headline holds
        for source in ("mock", "real"):                                                 # the arm code of package 4 leaves the field out
            arm = {k: v for k, v in self.good.items() if k != "delivered_with_touch"}
            record.check(dict(arm, source=source))
            record.check(dict(arm, source=source, delivered=False, cause="gripping"))
            with self.assertRaises(ValueError):
                record.check(dict(arm, source=source, delivered=False))
        with self.assertRaises(ValueError):
            record.check({k: v for k, v in self.good.items() if k != "delivered_with_touch"})

    def test_stream(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "a.jsonl"
            s = record.Stream(path, dict(source="mock", robot="x", controller="y", commit="z"))
            s.command(api.Command(t=0., q={"a": np.zeros(2)}, jaw={"a": api.Grip(.05, None)}), raw=[2048])
            s.reading(api.Reading(t=.1, age=.02, fresh=True, q={"a": np.zeros(2)}, load={"a": np.array([np.nan, .1])},
                                  jaw={"a": .05}, jaw_load={"a": .0}, wrist_N={"a": None}))
            s.end(1., stop="done")
            rows = record.read_stream(path)
            self.assertEqual([r["kind"] for r in rows], ["header", "cmd", "read", "end"])
            self.assertEqual(rows[2]["load"]["a"], [None, .1])


if __name__ == "__main__":
    unittest.main()
