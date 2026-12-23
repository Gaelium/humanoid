"""The arm behind the shared interface, on made-up time: limits, stops, the guard, the stop key, the fit and the gate.
Faults on the wall clock behind the real bridge code are arm/faults.py's job, through the queue."""
import argparse
import contextlib
import datetime
import io
import json
import os
import subprocess
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from arm import calibrate, checklist, fit, link, player, predict, robot, run, setup, simbus, stopkey, trial
from arm.bridge import drivers
from rig import api, play, record

CONFIG = setup.mock_config()
TEST = dict(object="block", pick="P4", goal="P6", turn=90)
AT = trial.place(TEST, trial.nominal_sheet())


def arm(**kw):
    q0 = player.home(trial.kinematics("stock"))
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


class Owner_s_hands:
    """A terminal and somebody at it who does as the screen says: Enter when the arm is there, Enter when torque is on, a key at the end.
    keys: other answers to these sentences."""

    def __init__(self, a, **keys):
        self.a, self.said = a, []
        self.keys = {**{"THERE": b"\n", "Torque is on": b"\n", "The motion is over": b" "}, **{k.replace("_", " "): v for k, v in keys.items()}}
        a.tell, a.hold = self.tell, run.hold

    def press(self, key):
        os.write(self.master, key)

    def tell(self, s):
        self.said.append(s)
        for start, key in self.keys.items():
            if s.strip().startswith(start) and key:
                self.press(key)
                time.sleep(.12)                     # the clock of the arm is made up, that of the key's thread is not

    def __enter__(self):
        self.master, self.slave = os.openpty()
        self.tty = open(self.slave, closefd=False)
        self.patch = mock.patch("sys.stdin", self.tty)
        self.patch.start()
        return self

    def __exit__(self, *_):
        self.patch.stop()
        self.tty.close()
        os.close(self.master), os.close(self.slave)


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
        self.stops(a, "overtemp", lambda: a.step(command(a, q0)), cut=None)     # and nobody knows whether servo 3 let go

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
        self.stops(a, "lost_messages", lambda: a.step(command(a, q0)), cut=None)       # a servo that says nothing does not confirm its torque-off either
        self.assertFalse(bus.on)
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
        self.assertIn("servo 1 reads the same place while its goal moved 0.08 rad", str(self.stops(a, "overload", go)))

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
        c = player.make(AT, robot.spec_for(CONFIG), {"a": trial.kinematics("stock")})
        a, bus, _ = arm()
        a.link.t.cost = lambda op: .11 if op == "read_state" else .005
        self.assertEqual(play.run(a, c), "done", a.why)
        bus.advance()
        self.assertTrue(trial.judge("block", list(bus.rows), AT["goal"])[0])


    def test_a_late_servo_still_closes_the_jaw(self):
        """It closes slowly, but a slow jaw is not a stopped one, and it does not hit a hard rim beyond the load limit."""
        for test in (TEST, dict(object="plate", pick="P4", goal="P4", turn=0)):
            for c in ({}, dict(delay_ms=120.)):
                r = trial.run(test, CONFIG, c, 1)
                self.assertTrue(r["delivered"], (test, c, r["metrics"]))

    def test_a_jaw_still_open_is_not_a_grip(self):
        p = player.make(AT, robot.spec_for(CONFIG), {"a": trial.kinematics("stock")})
        shut = next(s for s in p.segs if s.phase == "close")
        q0 = player.home(trial.kinematics("stock"))
        for mm, outcome in ((shut.width * 1e3 + 1., None), (shut.width * 1e3 + 20., "missed"), (2., "missed")):
            p.k, p.outcome = p.segs.index(shut), None
            p.finished(shut, mock.Mock(jaw={"a": 1e-3 * mm}, q={"a": q0}))
            self.assertEqual(p.outcome, outcome)

    def test_the_owner_s_try_holds_the_arm_until_a_key(self):
        """The path of a real try, on the mock: guided start, torque while the arm is held, Enter, nod, the motion, hold at the end, log."""
        a, bus, q0 = arm()
        bus.hand = True
        with tempfile.TemporaryDirectory() as tmp, Owner_s_hands(a) as owner, contextlib.redirect_stdout(io.StringIO()) as out:
            why, c, told, went = run.real_try(a, TEST, trial.nominal_sheet(), AT, tmp, "p1-block-03", ask=lambda s: "phone empty" if "film" in s else "")
            rows = record.read_stream(Path(tmp) / "p1-block-03.jsonl")
            self.assertEqual(run.free_id(tmp, "p1-block-03"), "p1-block-03b")       # had it broken off, the next one has its own id
        said = owner.said
        self.assertTrue(went)
        self.assertIn("\np1-block-03\n", out.getvalue())
        self.assertEqual((told["trial"], told["film"]), ("p1-block-03", "skipped: phone empty"))
        self.assertEqual({k: rows[0][k] for k in ("trial", "film", "started_at")}, {k: told[k] for k in ("trial", "film", "started_at")})
        self.assertLess(datetime.datetime.fromisoformat(told["started_at"]), datetime.datetime.fromisoformat(told["ended_at"]))
        self.assertEqual((why, c.outcome, a.why[0], a.why[2]), ("done", "finished", "owner_key", True))
        self.assertEqual((rows[-1]["kind"], rows[-1]["began"]), ("end", True))
        self.assertEqual([x["name"] for x in rows if x["kind"] == "mark"][:5], ["hold", "to start", "nod", "nod back", "approach"])
        self.assertFalse(bus.on)
        self.assertEqual([s.split(".")[0].strip() for s in said], ["THERE", "Torque is on and the arm holds itself", "The motion is over and the arm holds its pose", "Stopped: done, stop key"])

    def test_the_calibration_motion_has_the_stop_key_too(self):
        """``calibrate excite`` as the owner starts it, on the mock: a key in the middle stops the arm and half a log is put aside."""
        a, bus, q0 = arm()
        bus.hand = True
        step, n = calibrate.Excite.step, []

        def press(self, reading):
            n.append(1)
            if len(n) == 100:
                owner.press(b" ")
                time.sleep(.15)
            return step(self, reading)

        @contextlib.contextmanager
        def owner_arm(url, flag):
            yield a
        with tempfile.TemporaryDirectory() as tmp, Owner_s_hands(a) as owner, \
                mock.patch.object(run, "owner_arm", owner_arm), mock.patch.object(calibrate.Excite, "step", press), mock.patch("sys.argv", ["", "excite", tmp]), \
                mock.patch("builtins.input", lambda s: ""), contextlib.redirect_stdout(io.StringIO()) as said:
            calibrate.main()
            log = next(Path(tmp).glob("*-excite-00.jsonl"))
            self.assertEqual(record.read_stream(log)[0]["film"], f"{log.stem}.mp4")
            self.assertIsNone(fit.finished(Path(tmp)))      # half a log is not for the fit
        self.assertEqual((len(n), a.why[0], a.why[2], bus.on), (100, "owner_key", True, False))
        self.assertIn("Run it again", said.getvalue())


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
        return setup.check(dict(dict(port="/dev/ttyACM0", base_fixed=True, profile=dict(setup.mock_profile(), calibrated=True)), **kw))

    def test_nothing_about_the_built_arm_has_a_default(self):
        for k in setup.ASK:
            c = dict(port="x", base_fixed=True, profile={})
            del c[k]
            with self.assertRaisesRegex(setup.Refused, k):
                setup.check(c)
        with self.assertRaises(setup.Refused):
            setup.owner_config("/nonexistent/arm.json")
        with self.assertRaisesRegex(setup.Refused, "base"):     # and it stays off until the owner has said the base is fixed
            self.real(base_fixed=False)
        self.assertEqual({setup.mock_config().jaw, self.real().jaw}, {"stock"})

    def checked(self, tmp, **wrong):
        """The joint check of a mock arm whose servos were mounted off by up to 5 degrees, with a person's answers. wrong: joint that turns the other way, gap."""
        answers, said = iter(["forty", str(wrong.get("gap", "45,3"))]), []
        with calibrate.mock_owner(dict(zero_mrad=90.), clock=link.Clock()) as (a, hands):
            hands.ask = lambda text: next(answers) if "in mm" in text or "In mm" in text else "n" if "do this joint again" in text else ""
            hands.backwards = wrong.get("backwards")
            a.connect_only()
            out = calibrate.check_joints(a, Path(tmp) / "joints.json", hands, said.append)
            return out, said, hands.bus.zero

    def test_no_torque_before_every_joint_was_seen_to_turn_right(self):
        with tempfile.TemporaryDirectory() as tmp:
            good, _, zero = self.checked(tmp)                       # "forty" is asked again, "45,3" is a number
            self.assertTrue(good["ok"], good)
            self.assertEqual(json.loads((Path(tmp) / "joints.json").read_text()), good)
            first = json.loads((Path(tmp) / "profile-0.json").read_text())
            for j, z in zip(first["joints"], zero):                 # the zeros nobody knew, found by the known poses
                self.assertAlmostEqual((j["zeroOffsetTicks"] - 2048) * j["sign"] / 651.9, z, delta=.012)
            self.assertEqual(fit.joint_check(tmp, dict(zero_ticks=None, unknown={}, measured={}))["zero_ticks"], dict(gripper=good["jaw"]["zero_ticks"]))
            bad, said, _ = self.checked(tmp, backwards=3)
            self.assertEqual([r["ok"] for r in bad["rows"]], [True] * 3 + [False] + [True] * 3)
            self.assertIn("servo 4", " ".join(said))
            self.assertFalse(self.checked(tmp, gap=48.3)[0]["ok"])
        with self.assertRaisesRegex(setup.Refused, "only set by eye"):
            setup.guard_motion(self.real(profile=first, joints=good))
        done = fit.corrected(first, {})
        for joints in (None, bad, dict(good, ok=False), dict(good, turns=[]), dict(good, format="arm-joints/1")):
            with self.assertRaisesRegex(setup.Refused, "joint check"):
                setup.guard_motion(self.real(profile=done, joints=joints))
        setup.guard_motion(self.real(profile=done, joints=good))

    def test_a_wrong_zero_of_any_joint_keeps_torque_off(self):
        with tempfile.TemporaryDirectory() as tmp:
            good, *_ = self.checked(tmp)
            first = json.loads((Path(tmp) / "profile-0.json").read_text())
        for k in range(7):
            for degrees in (-30., -10., 10., 30.):
                profile = fit.corrected(json.loads(json.dumps(first)), {})
                profile["joints"][k]["zeroOffsetTicks"] += round(degrees * 11.38)
                with self.subTest(joint=k, degrees=degrees), self.assertRaisesRegex(setup.Refused, "wrong zero"):
                    setup.guard_motion(self.real(profile=profile, joints=good))
        profile = fit.corrected(first, {})                          # and a servo whose own zero was moved since
        profile["joints"][2]["homingOffsetRef"] = 340
        with self.assertRaisesRegex(setup.Refused, "new zeros"):
            setup.guard_motion(self.real(profile=profile, joints=good))

    def test_poses_that_do_not_fit_together(self):
        """One pose read while the arm was not as the text said."""
        with tempfile.TemporaryDirectory() as tmp:
            good, *_ = self.checked(tmp)
        kin, m = trial.kinematics("stock"), CONFIG.profile["joints"]
        angles = lambda raw: [(x - j["zeroOffsetTicks"]) / (j["sign"] * j["ticksPerRadian"]) for x, j in zip(raw, m)]
        table = [(angles(raw), .080 if both else 0., both) for raw, both in good["poses"]["table"]]
        self.assertLess(fit.first_zeros(table, angles(good["poses"]["straight"]), kin)[1], 1.)
        table[1][0][1] += .15
        self.assertGreater(fit.first_zeros(table, angles(good["poses"]["straight"]), kin)[1], calibrate.MISS_MM)

    def test_the_calibration_from_the_first_question_to_the_last(self):
        """Joint check, touches broken off and taken up again, fit: an arm built up to 5 degrees off ends within its own intervals, with no file edited by hand."""
        with tempfile.TemporaryDirectory() as tmp, calibrate.mock_owner(dict(zero_mrad=90., play_mrad=6.), clock=link.Clock()) as (a, hands), contextlib.redirect_stdout(io.StringIO()):
            tmp, asked = Path(tmp), []
            hands.ask = lambda text: "45.3" if "in mm" in text else ""
            a.connect_only()
            calibrate.check_joints(a, tmp / "joints.json", hands, lambda s: None)
            first = json.loads((tmp / "profile-0.json").read_text())
            a.config, a.mapping = setup.check(dict(port="mock", base_fixed=True, profile=first)), calibrate.mapping_from_profile(first)
            self.assertEqual(calibrate.touches(a, tmp / "touches.jsonl", ask=lambda s: asked.append(s) or ("q" if len(asked) == 6 else hands(s)), tell=lambda s: None), 5)
            self.assertEqual(calibrate.touches(a, tmp / "touches.jsonl", ask=lambda s: asked.append(s) or hands(s), tell=lambda s: None), 18)
            self.assertEqual(len(asked), 6 + 13)
            f = fit.joint_check(tmp, fit.fit(tmp))
            done = fit.corrected(first, f["zero_ticks"])
            left = [abs((j["zeroOffsetTicks"] - 2048) * j["sign"] / .6519 - 1e3 * z) for j, z in zip(done["joints"], hands.bus.zero)]
        self.assertLess(max(left[1:5]), f["ranges"]["zero_mrad"][1])
        self.assertLess(left[5], f["ranges"]["roll_mrad"][1])
        self.assertLess(f["ranges"]["roll_mrad"][1], 45.)
        self.assertEqual([k for k in predict.jobs(f, done)[0]["assumed"] if k.startswith(("zero", "play", "roll"))], [])

    def test_the_words_of_the_joint_check_are_the_model_s(self):
        k = trial.kinematics("stock")
        q = player.home(k)                                      # reaches along -y: right is -x, up is +z
        p, R = k.fk(q)
        tip = lambda x: k.fk(x)[0] - p
        d = [tip(q + .1 * e) for e in np.eye(6)]
        self.assertTrue(d[0][0] < -.01 and d[1][2] > .01 and d[2][2] > .01 and d[3][2] < -.005 and d[4][0] < -.005, d)
        turned = k.fk(q + .1 * np.eye(6)[5])[1]
        self.assertGreater(float(np.cross(R[:, 1], turned[:, 1]) @ R[:, 0]), .09)       # about the way it points: clockwise from behind
        self.assertLess(k.jaw.to_open(1.), k.jaw.to_open(.5))

    def test_the_real_arm_needs_the_owner(self):
        class Tty:
            isatty = staticmethod(lambda: True)

        class Pipe:
            isatty = staticmethod(lambda: False)
        with mock.patch.object(setup, "looks_like_serial_port", lambda p: True), self.assertRaisesRegex(setup.Refused, "agent"):
            setup.guard(self.real(), True, {"CLAUDECODE": "1"}, Tty)
        with mock.patch.object(setup, "looks_like_serial_port", lambda p: True), mock.patch.object(setup, "programs_above", lambda: [("node codex", set())]), \
                self.assertRaisesRegex(setup.Refused, "agent"):
            setup.guard(self.real(), True, {}, Tty)         # an emptied environment does not hide who started it
        with mock.patch.object(setup, "looks_like_serial_port", lambda p: True), mock.patch.object(setup, "programs_above", lambda: [("bash", {"HOME"}), ("gnome-terminal-server", set())]):
            setup.guard(self.real(), True, {}, Tty)         # the only combination that passes
            for config, flag, env, stdin in ((self.real(), False, {}, Tty), (self.real(), True, {"SIMQ_HOME": "x"}, Tty), (self.real(), True, {"SIMQ_SMOKE": "1"}, Tty),
                                             (self.real(), True, {"CLAUDECODE": "1"}, Tty), (self.real(), True, {"CODEX_CI": "1"}, Tty), (self.real(), True, {"CURSOR_TRACE_ID": "1"}, Tty),
                                             (self.real(), True, {"CLAUDE_CODE_CHILD_SESSION": "1"}, Tty), (self.real(), True, {}, Pipe)):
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
        at = [page.index(x) for x in ("1. Fix the base", "2. Wake it up", "3. Film every motion", "4. Calibrate", "5. First pick", "Block, 20 tries", "Spoon, 20 tries", "Plate rim, 20 tries", "Camera depth")]
        self.assertNotIn("48 mm", page)
        self.assertEqual(at, sorted(at))
        self.assertEqual(len(checklist.blanks()["depth"]), 15)
        for k in setup.ASK:
            self.assertIn(f"&quot;{k}&quot;: ", page)


class Feel(unittest.TestCase):
    def test_only_where_the_search_can_reach_the_table(self):
        k, spec = trial.kinematics("stock"), robot.spec_for(CONFIG)
        phases = lambda test: [s.phase for s in player.plan(trial.place(test, trial.nominal_sheet()), spec, k, feel=True)]
        self.assertNotIn("+feel table", phases(TEST))               # the hand holds a block 14 mm up
        self.assertIn("+feel table", phases(dict(object="spoon", pick="P5", goal="P8", turn=90)))

    def test_the_spoon_is_found_on_a_table_3_mm_too_high(self):
        test = dict(object="spoon", pick="P5", goal="P8", turn=90)
        r = trial.run(test, CONFIG, dict(low_mm=3.), 1, options=dict(feel=True))
        self.assertTrue(r["delivered"], r["metrics"])
        self.assertAlmostEqual(r["metrics"]["felt_mm"], 3., delta=.6)
        self.assertTrue(0. < r["metrics"]["touch_N"] <= trial.TOUCH_N)
        self.assertFalse(trial.run(test, CONFIG, dict(low_mm=3.), 1)["delivered"])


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
            self.assertEqual(set(f["ranges"]), {*simbus.KEYS, "roll_mrad"})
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
        for path in predict.FOLDER.glob("*.json"):          # nothing is frozen before the arm is calibrated
            self.assertEqual(json.loads(path.read_text())["status"], "calibrated")

    def test_a_committed_prediction_opens_the_gate_and_the_runner_plays_it(self):
        """The whole way of a try, with a folder of its own as the repository: refused, committed, played in order, scored."""
        p = dict(status="uncalibrated", jaw="stock", profile="mock", code=trial.plays_hash(), sheet=None, margin=.15, ranges=predict.ASSUMED, objects=dict(
            block=dict(expected_rate=1., twenty_tries_90=[2, 2], options={}, tests=[TEST, dict(TEST, pick="P5", goal="P8")])))
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(predict, "HERE", Path(tmp).resolve() / "arm"), \
                mock.patch.object(predict, "FOLDER", Path(tmp).resolve() / "arm" / "predictions"):
            git = lambda *a: subprocess.run(["git", "-C", tmp, "-c", "user.name=t", "-c", "user.email=t@t", *a], check=True, capture_output=True)
            path = predict.FOLDER / "p.json"
            path.parent.mkdir(parents=True)
            path.write_text(json.dumps(p))
            git("init")
            with self.assertRaisesRegex(setup.Refused, "not committed"):
                predict.check(path, CONFIG, "block")
            git("add", "-A"), git("commit", "-m", "prediction")
            self.assertEqual(predict.check(path, CONFIG, "block"), p)
            with self.assertRaisesRegex(setup.Refused, "own calibration"):
                predict.check(path, setup.check(dict(port="/dev/ttyACM0", base_fixed=True, profile=setup.mock_profile())), "block")
            a = argparse.Namespace(prediction=str(path), object="block", out=tmp + "/tries", hidden_arm=3, fast=True)
            got = [run.next_try(a, CONFIG, p) for _ in range(3)]
            self.assertEqual([r and r["request"]["test"]["pick"] for r in got], ["P4", "P5", None])
            self.assertEqual([(r["trial"], r["film"]) for r in got[:2]], [("p-block-00", "skipped: mock arm"), ("p-block-01", "skipped: mock arm")])
            self.assertTrue(all(record.read_stream(Path(a.out) / f"{r['trial']}.jsonl")[0]["started_at"] == r["started_at"] < r["ended_at"] for r in got[:2]))
            (Path(a.out) / "p-block-02.jsonl").write_text("")               # the program died during a try
            s = run.score(a.prediction, a.out, p)[0]
            self.assertEqual((s["source"], s["tries"], s["of"], s["broke_off_without_result"]), (["mock"], 2, 2, ["p-block-02"]))
            path.write_text(json.dumps(dict(p, margin=.9)))
            with self.assertRaisesRegex(setup.Refused, "not committed"):
                predict.check(path, CONFIG, "block")

    def test_tries_are_taken_in_order_and_kept(self):
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp) / "p.json").write_text("{}")
            r = dict(delivered=True, source="mock", request=dict(set="p", task="block"), hashes=dict(prediction=run.fingerprint(Path(tmp) / "p.json")))
            (Path(tmp) / "tries.jsonl").write_text(json.dumps(r) + "\n")
            self.assertEqual(len(run.tries(tmp, "x/p.json", "block")[1]), 1)
            self.assertEqual(len(run.tries(tmp, "x/p.json", "spoon")[1]), 0)
            run.same_prediction(tmp, Path(tmp) / "p.json")
            (Path(tmp) / "p.json").write_text("{ }")
            with self.assertRaisesRegex(setup.Refused, "new name"):         # changed after a try, committed or not
                run.same_prediction(tmp, Path(tmp) / "p.json")
            s = run.score(Path(tmp) / "p.json", tmp, dict(margin=.15, status="uncalibrated", objects=dict(block=dict(expected_rate=.8, tests=[0] * 20, twenty_tries_90=[10, 20]))))
            self.assertEqual((s[0]["worked"], s[0]["tries"], s[0]["within_15_points"], s[0]["of_this_file"]), (1, 1, None, False))
        with mock.patch("sys.argv", ["", "try", "--prediction", "p.json", "--object", "block", "--out", "/tmp/elsewhere", "--owner-at-the-switch"]), \
                self.assertRaisesRegex(setup.Refused, "nowhere else"):
            run.main()


if __name__ == "__main__":
    unittest.main()
