"""The arm behind the shared interface, on made-up time: limits, stops, the guard, the stop key, the fit and the gate.
Faults on the wall clock behind the real bridge code are arm/faults.py's job, through the queue."""
import json
import os
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from arm import calibrate, checklist, fit, link, player, predict, robot, run, setup, simbus, stopkey, trial
from arm.bridge import drivers
from rig import api, play, record

CONFIG = setup.mock_config("left", "parallel48")
TEST = dict(object="block", pick="P4", goal="P6", turn=90)
AT = trial.place(TEST, trial.nominal_sheet())


def arm(**kw):
    q0 = player.home(trial.kinematics("parallel48"))
    scene, _ = trial.scene(TEST, {}, 1, trial.nominal_sheet())
    a, bus = trial.direct(CONFIG, scene, q0, **kw)
    return a, bus, q0


def ready():
    a, bus, q0 = arm()
    a.connect()
    a.enable()
    return a, bus, q0


def command(a, q0, open_m=.04, force=None):
    return api.Command(t=a.reading.t, q={"a": np.array(q0)}, jaw={"a": api.Grip(open_m, force)})


class Loop(unittest.TestCase):
    def stops(self, a, reason, act, cut=True):
        with self.assertRaises(api.Stopped) as s:
            act()
        self.assertEqual((s.exception.reason, s.exception.torque_cut), (reason, cut), s.exception)
        self.assertEqual(a.state, "stopped")
        return s.exception

    def test_block_is_moved_through_the_one_loop(self):
        with tempfile.TemporaryDirectory() as tmp:
            r = trial.run(TEST, CONFIG, {}, 1, stream=Path(tmp) / "run.jsonl")
            rows = record.read_stream(Path(tmp) / "run.jsonl")
        self.assertTrue(r["delivered"], r["metrics"])
        self.assertEqual({x["kind"] for x in rows}, {"header", "mark", "cmd", "read", "end"})
        self.assertTrue(all(len(x["raw"]) == 7 for x in rows if x["kind"] in ("cmd", "read")))
        self.assertNotIn("errors", json.dumps(rows[0]))
        from arm.replay import replay
        self.assertLess(max(replay(rows)["rms_mrad"]), 3.)

    def test_command_outside_limits_is_never_sent(self):
        for joint, value in ((3, 2.), (0, np.nan), (5, np.inf)):
            a, bus, q0 = ready()
            n, bad = a.writes, np.array(q0)
            bad[joint] = value
            self.stops(a, "joint_limit", lambda: a.step(command(a, bad)))
            self.assertEqual(a.writes, n)
            self.assertFalse(bus.on)
        a, bus, q0 = ready()
        self.stops(a, "joint_limit", lambda: a.step(command(a, q0, open_m=.2)))

    def test_every_servo_is_checked_every_cycle(self):
        for kind, reason in (("thermal", "overtemp"), ("overload", "overload")):
            for servo in range(1, 8):
                a, bus, q0 = ready()
                bus.inject_fault(kind, [servo])
                a.step(command(a, q0))                      # one bad reading may be a bad byte
                self.assertIn(f"servo {servo}", str(self.stops(a, reason, lambda: a.step(command(a, q0)))))

    def test_heat_is_seen_while_another_servo_is_silent(self):
        a, bus, q0 = ready()
        bus.mute = {3}
        bus.inject_fault("thermal", [6])
        a.step(command(a, q0))
        self.stops(a, "overtemp", lambda: a.step(command(a, q0)))

    def test_one_bad_reading_does_not_stop(self):
        a, bus, q0 = ready()
        for _ in range(3):
            bus.inject_fault("overload", [2])
            a.step(command(a, q0))
            bus.clear_faults()
            a.step(command(a, q0))
        self.assertEqual(a.state, "enabled")

    def test_silent_servo_and_failed_bus(self):
        a, bus, q0 = ready()
        bus.mute = {3}
        self.assertFalse(a.step(command(a, q0)).fresh)
        a.step(command(a, q0)), a.step(command(a, q0))
        self.stops(a, "lost_messages", lambda: a.step(command(a, q0)))
        a, bus, q0 = ready()
        bus.inject_fault("buserror")
        self.stops(a, "bus_error", lambda: a.step(command(a, q0)), cut=False)
        self.assertTrue(bus.on)                             # and the arm says so instead of claiming a cut
        self.assertFalse(a.keep_cutting(.3))
        bus.clear_faults()
        self.assertTrue(a.keep_cutting(.3))
        self.assertFalse(bus.on)

    def test_a_joint_that_does_not_follow(self):
        """Seen without any load reading: a deaf servo, or one that reports no load."""
        a, bus, q0 = ready()
        bus.deaf = True
        far = np.array(q0) + [.08, 0., 0., 0., 0., 0.]

        def go():
            for _ in range(60):
                a.step(command(a, far))
        self.assertIn("servo 1 stays 0.08", str(self.stops(a, "overload", go)))

    def test_no_goal_can_follow_the_stop_key(self):
        a, bus, q0 = ready()
        a.key()
        self.assertFalse(bus.on)
        n = a.writes
        self.stops(a, "owner_key", lambda: a.step(command(a, q0)))
        with self.assertRaises(link.LinkError):
            a.link.write_targets([])
        self.assertEqual(a.writes, n)

    def test_late_controller_is_a_dead_man(self):
        a, bus, q0 = ready()
        a.clock.t += .5
        self.stops(a, "deadman", lambda: a.step(command(a, q0)))

    def test_a_stop_is_latched_and_nothing_reconnects(self):
        a, bus, q0 = ready()
        asked = []
        a.link.request, ask = lambda op, **kw: asked.append(op) or ask(op, **kw), a.link.request
        a.stop("overload", "test")
        for act in (lambda: a.step(command(a, q0)), a.enable, a.connect, a.connect_only):
            self.stops(a, "overload", act)
        a.stop("done")
        self.assertEqual(a.why[0], "overload")
        self.assertEqual(asked, ["estop"])

    def test_goals_move_no_faster_than_the_cap(self):
        a, bus, q0 = ready()
        far = np.array(q0) + [.5, 0., 0., 0., 0., 0.]
        first, before = a.goal[0], a.clock()
        for _ in range(10):
            a.step(command(a, far))
        self.assertLessEqual(a.goal[0] - first, a.limits.max_speed * (a.clock() - before) + 1e-9)

    def test_load_limit_must_be_under_the_torque_limit(self):
        with self.assertRaises(ValueError):
            arm(limits=robot.Limits(max_load=.7))

    def test_a_slow_bus_still_works(self):
        """Seven servos may take 0.11 s to read on the real USB adapter."""
        c = player.make(AT, robot.spec_for(CONFIG), {"a": trial.kinematics("parallel48")})
        a, bus, _ = arm()
        a.link.t.cost = lambda op: .11 if op == "read_state" else .005
        self.assertEqual(play.run(a, c), "done", a.why)
        bus.advance()
        self.assertTrue(trial.judge("block", list(bus.rows), AT["goal"])[0])


    def test_the_owner_s_try_holds_the_arm_until_a_key(self):
        """The path of a real try, on the mock: guided start, stop key, hold at the end, log."""
        master, slave = os.openpty()
        said = []

        def tell(s):
            said.append(s)
            if s.startswith("Finished"):
                os.write(master, b" ")
        a, bus, q0 = arm()
        a.tell, a.hold = tell, run.hold
        with tempfile.TemporaryDirectory() as tmp, open(slave, closefd=False) as tty, mock.patch("sys.stdin", tty):
            why, c = run.real_try(a, TEST, trial.nominal_sheet(), AT, Path(tmp) / "run.jsonl", ask=lambda s: "")
            rows = record.read_stream(Path(tmp) / "run.jsonl")
        os.close(master), os.close(slave)
        self.assertEqual((why, c.outcome, a.why[0], a.why[2]), ("done", "finished", "owner_key", True))
        self.assertEqual(rows[-1]["kind"], "end")
        self.assertFalse(bus.on)
        self.assertEqual(len(said), 1)


class Wire:
    """A transport with prepared answers."""

    def __init__(self, *answers):
        self.answers, self.sent = list(answers), []

    def send(self, text):
        self.sent.append(json.loads(text))

    def recv(self, timeout):
        x = self.answers.pop(0) if self.answers else TimeoutError()
        if isinstance(x, Exception):
            raise x
        return json.dumps(dict(dict(reqId=self.sent[-1]["reqId"], bridge=dict(protocolVersion=4)), **x))

    def close(self):
        pass


class Answers(unittest.TestCase):
    def test_reasons(self):
        for answer, reason, refused in ((TimeoutError(), "bus_hang", False), (ConnectionResetError(), "disconnect", False), (EOFError(), "disconnect", False),
                                        (dict(ok=False, error="mock bus error"), "bus_error", True),
                                        (dict(ok=False, error="safety tripped: overheat: servo 3"), "overtemp", False),
                                        (dict(event="safety_estop", reason="command watchdog: no targets for 460ms"), "deadman", False),
                                        (dict(event="safety_estop", reason="overload: servo 2 load 0.95"), "overload", False)):
            wire = link.Link("", "", transport=Wire(dict(ok=True), answer))
            with self.assertRaises(link.LinkError) as e:
                wire.read_state([1])
            self.assertEqual((e.exception.reason, e.exception.refused), (reason, refused))

    def test_a_pushed_stop_is_not_taken_for_the_answer_to_our_own(self):
        wire = link.Link("", "", transport=Wire(dict(ok=True), dict(event="safety_estop", reason="overload: x"), dict(ok=False, error="bus failed")))
        with self.assertRaises(link.LinkError) as e:
            wire.request("estop")
        self.assertTrue(e.exception.refused)


class Owner(unittest.TestCase):
    def real(self, **kw):
        return setup.check(dict(dict(side="left", jaw="stock", port="/dev/ttyACM0", base_on_table=True, profile=dict(calibrated=True)), **kw))

    def test_nothing_about_the_built_arm_has_a_default(self):
        for k in setup.ASK:
            c = dict(side="left", jaw="stock", port="x", base_on_table=True, profile={})
            del c[k]
            with self.assertRaisesRegex(setup.Refused, k):
                setup.check(c)
        with self.assertRaises(setup.Refused):
            setup.owner_config("/nonexistent/arm.json")

    def test_the_real_arm_needs_the_owner(self):
        class Tty:
            isatty = staticmethod(lambda: True)

        class Pipe:
            isatty = staticmethod(lambda: False)
        with mock.patch.object(setup, "looks_like_serial_port", lambda p: True):
            setup.guard(self.real(), True, {}, Tty)         # the only combination that passes
            for config, flag, env, stdin in ((self.real(), False, {}, Tty), (self.real(), True, {"SIMQ_HOME": "x"}, Tty), (self.real(), True, {"SIMQ_SMOKE": "1"}, Tty),
                                             (self.real(), True, {"CLAUDECODE": "1"}, Tty), (self.real(), True, {}, Pipe),
                                             (self.real(profile=dict(calibrated=False)), True, {}, Tty)):
                with self.assertRaises(setup.Refused):
                    setup.guard(config, flag, env, stdin)
        with self.assertRaises(setup.Refused):
            setup.guard(self.real(port="COM"), True, {}, Tty)

    def test_a_real_robot_cannot_even_be_built_here(self):
        with self.assertRaises(setup.Refused):
            robot.ArmRobot(self.real(), None, None, owner=False)
        with mock.patch.dict(os.environ, SIMQ_HOME="x"), self.assertRaises(setup.Refused):
            robot.ArmRobot(self.real(), None, None, owner=True)
        for protocol in (n for n in drivers.available() if n != "mock"):    # nor the bridge's own driver, however it is started
            with self.assertRaises(PermissionError), mock.patch.object(setup, "owner_config", self.real):
                drivers.create(protocol)
        self.assertGreater(len(drivers.available()), 1)
        drivers.create("mock")

    def test_stop_key_runs_in_its_own_thread(self):
        master, slave = os.openpty()
        hit = []
        with stopkey.StopKey(slave, lambda: hit.append(time.monotonic())) as k:
            t = time.monotonic()
            os.write(master, b"x")
            time.sleep(.15)                                 # the loop is busy
            self.assertTrue(hit and hit[0] - t < .1 and k.pressed)
        os.close(master), os.close(slave)
        with open(os.devnull) as f, self.assertRaises(RuntimeError):
            stopkey.StopKey(f.fileno()).__enter__()

    def test_the_owner_page(self):
        page = checklist.checklist()
        at = [page.index(x) for x in ("1. Sizes", "2. Grip and slip", "3. Camera depth", "4. Arm calibration", "Block, 20 tries", "Spoon, 20 tries", "Plate rim, 20 tries")]
        self.assertEqual(at, sorted(at))
        self.assertEqual(len(checklist.blanks()["depth"]), 15)
        for k in setup.ASK:
            self.assertIn(k, page)


class Numbers(unittest.TestCase):
    def test_touches_give_zeros_and_play(self):
        q, zero = calibrate.hidden_touches(dict(zero_mrad=10., play_mrad=8.), 1, noise=False)
        f = fit.fit_touches(np.array(list(q.values())), list(q))
        for n, z in zip(("shoulder_lift", "elbow_flex", "wrist_flex", "wrist_yaw_joint"), zero[1:]):
            self.assertAlmostEqual(f["zero"][n]["value"], z, delta=.003)
        self.assertAlmostEqual(f["play"]["value"], .008, delta=.001)

    def test_what_was_not_measured_is_unknown(self):
        with tempfile.TemporaryDirectory() as tmp:
            f = fit.fit(tmp)
            self.assertEqual(set(f["ranges"].values()), {None})
            self.assertLessEqual({*simbus.KEYS, "servo"}, set(f["unknown"]))
            self.assertEqual(set(f["ranges"]), set(simbus.KEYS))
            (Path(tmp) / "measurements.json").write_text(json.dumps(dict(checklist.blanks(), slip=[
                dict(object=o, press_g=1000., pull_g=p) for o, p in (("block", 400.), ("block", 360.), ("block", 440.), ("spoon", 270.), ("spoon", 300.), ("spoon", 330.))])))
            f = fit.fit(tmp)
            np.testing.assert_allclose(f["ranges"]["mu_scale"], [.9, 1.1])
        used = predict.jobs(f, None)[0]
        self.assertEqual(used["ranges"]["pos_mm"], predict.ASSUMED["pos_mm"])
        self.assertNotIn("mu_scale", used["assumed"])
        self.assertFalse(used["calibrated"])

    def test_the_gate(self):
        with self.assertRaisesRegex(setup.Refused, "No prediction"):
            predict.check("/tmp/none.json", CONFIG, "block")
        predict.FOLDER.mkdir(exist_ok=True)
        with tempfile.NamedTemporaryFile("w", dir=predict.FOLDER, suffix=".json") as f:
            f.write("{}")
            f.flush()
            with self.assertRaisesRegex(setup.Refused, "not committed"):
                predict.check(f.name, CONFIG, "block")
        for path in predict.FOLDER.glob("*.json"):          # those that are committed are for this code
            p = json.loads(path.read_text())
            self.assertTrue(p["simulated"] and p["status"] == "uncalibrated" and p["assumed"])
            self.assertTrue(all(len(o["tests"]) in (0, 20) for o in p["objects"].values()))

    def test_tries_are_taken_in_order_and_kept(self):
        with tempfile.TemporaryDirectory() as tmp:
            r = dict(delivered=True, source="mock", request=dict(set="p", task="block"))
            (Path(tmp) / "tries.jsonl").write_text(json.dumps(r) + "\n")
            self.assertEqual(len(run.tries(tmp, "x/p.json", "block")[1]), 1)
            self.assertEqual(len(run.tries(tmp, "x/p.json", "spoon")[1]), 0)
            s = run.score("x/p.json", tmp, dict(margin=.15, status="uncalibrated", objects=dict(block=dict(expected_rate=.8, tests=[0] * 20, twenty_tries_90=[10, 20]))))
            self.assertEqual((s[0]["worked"], s[0]["tries"], s[0]["within_15_points"]), (1, 1, None))


if __name__ == "__main__":
    unittest.main()
