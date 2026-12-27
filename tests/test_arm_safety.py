"""What must hold before the arm gets power: nothing leaves it powered without saying so, nobody but the owner starts it, and a wrong or failing
part stops it. The servo driver runs here against servos in memory; nothing in this file can open a serial port."""
import ast
import argparse
import asyncio
import contextlib
import datetime
import dataclasses
import errno
import importlib
import io
import json
import os
import pty
import re
import select
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from arm import calibrate, firm, fit, kit, link, mockbridge, player, robot, run, setup, trial, watch, why
from arm.bridge.drivers import Unconfirmed, feetech
from arm.kin import HERE, WAYS
from rig import api, record
from tests.test_arm import AT, CONFIG, TEST, Owner_s_hands, arm, command, ready

IDS = [1, 2, 3, 4, 5, 6, 7]
DEFAULTS = {33: 0, 40: 0, 41: 0, 46: 0, 47: 0, 48: 1000 & 255, 49: 1000 >> 8, 56: 0, 57: 8, 42: 0, 43: 8, 62: 120, 63: 30}


class Servos:
    """Stands in for serial.Serial: seven servos of the STS family that answer packets from memory. No port is involved."""

    def __init__(self, *_, **__):
        self.memory = {i: dict(DEFAULTS) for i in IDS}
        self.out, self.silent, self.stuck = b"", set(), {}      # stuck: {(servo, register): value} that no write changes
        self.lose, self.unplugged, self.late = 0, False, b""    # lose: so many of the next packets never arrive. late: comes before the next answer
        self.is_open, self.baudrate = True, 0
        self.wide = True                                        # False: a read of more than 20 bytes gets no answer

    in_waiting = property(lambda self: len(self.out))

    def flush(self):
        pass

    def reset_input_buffer(self):
        if self.unplugged:
            raise OSError(errno.EIO, "unplugged")
        self.out = b""

    def close(self):
        self.is_open = False

    def read(self, n):
        a, self.out = self.out[:n], self.out[n:]
        return a

    def write(self, packet):
        if self.unplugged:
            raise OSError(errno.EIO, "unplugged")
        packet = bytes(packet)
        sid, kind, body = packet[2], packet[4], packet[5:-1]
        if self.lose:
            self.lose -= 1
            return len(packet)
        if kind == 0x83:
            first, size = body[0], body[1]
            for k in range(2, len(body), size + 1):
                self.store(body[k], first, body[k + 1:k + 1 + size])
        elif sid in self.memory and sid not in self.silent:
            data = b""
            if kind == 3:
                self.store(sid, body[0], body[1:])
            elif kind == 2:
                if body[1] > 20 and not self.wide:
                    return len(packet)
                data = bytes(self.memory[sid].get(body[0] + k, 0) for k in range(body[1]))
            answer = bytes([sid, len(data) + 2, 0]) + data
            self.out += self.late + b"\xff\xff" + answer + bytes([~sum(answer) & 255])
            self.late = b""
        return len(packet)

    def store(self, sid, first, data):
        if sid in self.memory and sid not in self.silent:
            for k, b in enumerate(data):
                self.memory[sid][first + k] = self.stuck.get((sid, first + k), b)


class Kit(unittest.TestCase):
    """What can make servos move is on no path. Only the guarded driver gets at it."""
    ASK = "import importlib.util as u; print([n for n in ('serial', 'scservo_sdk') if u.find_spec(n)])"

    def python(self, code, cwd, **env):
        r = subprocess.run([sys.executable, "-c", code], cwd=cwd, capture_output=True, text=True, timeout=120, env={k: v for k, v in dict(os.environ, **env).items() if v is not None})
        return (r.stdout + r.stderr).strip()

    def test_the_shared_environment_does_not_have_it(self):
        with tempfile.TemporaryDirectory() as tmp:
            for where in (tmp, HERE.parent, HERE.parent / "scripts"):
                self.assertEqual(self.python(self.ASK, where), "[]", where)
            self.assertEqual(self.python(self.ASK, tmp, PYTHONPATH=None, SIMQ_HOME=None, PYTHONNOUSERSITE=None), "[]")     # a plain python, without scripts/env.sh

    def test_nothing_of_the_project_brings_it_in(self):
        """Every module that a job or another bridge may import, then the driver itself, without an owner."""
        code = ("import sys\nfrom arm import calibrate, collect, faults, fit, kit, mockbridge, predict, replay, run, sweep, watch\nimport arm.bridge.__main__\nfrom arm.bridge import drivers\n"
                "from arm.bridge.drivers.feetech import FeetechBus\n"
                "for f in (lambda: drivers.create('feetech-sts'), lambda: FeetechBus().open('/nonexistent/port', 1000000, [1]), lambda: kit.load('feetech-sts', '/nonexistent/port')):\n"
                "    try: f(); print('PASSED')\n    except (PermissionError, SystemExit) as e: print('refused')\n"
                "print([n for n in sys.modules if n.split('.')[0] in ('serial', 'scservo_sdk')], any('servokit' in p for p in sys.path))")
        for env in ({}, dict(SIMQ_HOME="x"), dict(SIMQ_HOME=None)):
            self.assertEqual(self.python(code, HERE.parent, **env).splitlines(), ["refused"] * 3 + ["[] False"])

    def test_a_queue_job_s_copy_has_no_kit_beside_it(self):
        """Jobs run from a copy of a commit in the queue's own folder. There even the call of the tests finds nothing."""
        with tempfile.TemporaryDirectory() as tmp:
            copy = Path(tmp) / "exports" / ("0" * 40)
            shutil.copytree(HERE, copy / "arm", ignore=shutil.ignore_patterns("__pycache__", "results"))
            shutil.copytree(HERE.parent / "rig", copy / "rig", ignore=shutil.ignore_patterns("__pycache__"))
            self.assertEqual(self.python("from arm import kit\nprint(kit.FOLDER.exists())\nclass Port: pass\ntry: kit.load('feetech-sts', 'x', Port)\nexcept PermissionError as e: print('refused')", copy, PYTHONPATH=None), "False\nrefused")

    @unittest.skipUnless((HERE.parent.parent.parent / "robot-sim").is_dir(), "robot-sim is not here")
    def test_simulo_s_own_bridge_finds_no_kit(self):
        folder = HERE.parent.parent.parent / "robot-sim" / "packages" / "robot-sim-bridge"
        self.assertEqual(self.python(self.ASK, folder), "[]")                       # so the next line can reach no port
        said = self.python("import sys; sys.dont_write_bytecode = True\nfrom bridge import drivers\ntry: drivers.create('feetech-sts').open('/nonexistent/port', 1000000, [1]); print('OPENED')\n"
                           "except Exception as e: print(type(e).__name__, e)", folder)
        self.assertNotIn("OPENED", said)
        self.assertIn("scservo_sdk", said)

    def test_only_the_locked_files_are_taken(self):
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(kit, "FOLDER", Path(tmp)), mock.patch.dict(sys.modules):
            [sys.modules.pop(n) for n in list(sys.modules) if n.split(".")[0] in ("serial", "scservo_sdk")]
            (Path(tmp) / "scservo_sdk.py").write_text("raise SystemExit('another program ran')")
            with self.assertRaisesRegex(PermissionError, "not the locked servo kit"):
                kit.load("feetech-sts", "x", Servos)
        for name in ("requirements-arm.txt", "requirements-servokit.txt"):
            lines = [x.split("==")[0] for x in (HERE.parent / name).read_text().splitlines() if "==" in x and x[0] != "#"]
            self.assertEqual(sorted(lines), {"requirements-arm.txt": ["websockets"], "requirements-servokit.txt": ["feetech-servo-sdk", "pyserial"]}[name])

    def test_the_guard_comes_first(self):
        order = []
        away = {n: None for n in list(sys.modules) if n.split(".")[0] in ("serial", "scservo_sdk")}
        with mock.patch.dict(sys.modules), mock.patch.object(kit, "FOLDER", Path("/nowhere")):
            [sys.modules.pop(n) for n in away]
            with mock.patch.object(setup, "guard_bus", lambda *a: order.append("guard")), mock.patch.object(kit, "fingerprint", lambda f: order.append("kit")), self.assertRaisesRegex(PermissionError, "not there"):
                kit.load("feetech-sts", "a port")
            with mock.patch.object(setup, "guard_bus", side_effect=PermissionError("no owner")), self.assertRaisesRegex(PermissionError, "no owner"):
                kit.load("feetech-sts", "a port")
        self.assertEqual(order, ["guard"])

    def test_the_kit_opens_in_no_other_way(self):
        """Round 3 had kit.unlocked(), one line that opened the kit without any guard. Now a class must stand in for the port first, and it must not reach a device."""
        opens = [n for n, f in vars(kit).items() if callable(f) and getattr(f, "__module__", "") == "arm.kit"]
        self.assertEqual(sorted(opens), ["absent", "fingerprint", "load"])

        class File(io.FileIO):
            pass

        class Handle:
            def fileno(self):
                return 3
        for instead in (File, Handle, io.BytesIO, "serial.Serial", object()):
            with self.assertRaisesRegex(PermissionError, "in memory"):
                kit.load("feetech-sts", "a port", instead)
        if kit.FOLDER.is_dir():
            said = self.python("from arm import kit\nclass Port: pass\nkit.load('feetech-sts', 'x', Port)\nimport serial, serial.serialposix, scservo_sdk\nfrom scservo_sdk import port_handler\n"
                               "print({c is Port for c in (serial.Serial, serial.serialposix.Serial, port_handler.serial.Serial, serial.serial_for_url)})\ntry: kit.load('feetech-sts', '/nonexistent/port')\nexcept PermissionError: print('refused')", HERE.parent)
            self.assertEqual(said, "{True}\nrefused")


@unittest.skipUnless(kit.FOLDER.is_dir(), "the servo kit is not on this computer")
class Driver(unittest.TestCase):
    def setUp(self):
        self.asked = []
        kit.load("feetech-sts", "a port in memory", Servos)     # the serial port is replaced before anything can open one, and stays so in this process
        for p in (mock.patch.object(kit, "load", lambda *a: setup.guard_bus(*a)), mock.patch.object(setup, "guard_bus", lambda *a: self.asked.append(a))):
            p.start()
            self.addCleanup(p.stop)
        self.bus = feetech.FeetechBus()
        self.bus.open("a port in memory", 1000000, IDS)
        self.s = self.bus._port.ser
        self.assertIsInstance(self.s, Servos)

    def on(self):
        return [i for i in IDS if self.s.memory[i][40]]

    def test_connect_and_power(self):
        self.bus.set_torque_limit(.6, IDS), self.bus.set_acceleration(50, IDS), self.bus.set_goal_speed(900, IDS)
        self.bus.set_torque(True, IDS)
        r = self.bus.read_positions(IDS)
        self.assertEqual({(x.torque, x.limit, x.acceleration, x.speed, x.ticks, x.voltage, x.temperature) for x in r}, {(True, .6, 50, 900, 2048, 12., 30)})
        self.assertEqual(self.asked, [("feetech-sts", "a port in memory", False), ("feetech-sts", "a port in memory"), ("feetech-sts", None, True)])
        self.assertEqual(self.bus.mode, "wide")
        self.bus.set_torque(False, IDS)
        self.assertEqual(self.on(), [])

    def test_a_lost_torque_off_is_repeated(self):
        for lost in (1, 2, 3):
            self.bus.set_torque(True, IDS)
            self.s.lose = lost
            self.bus.set_torque(False, IDS)
            self.assertEqual(self.on(), [])

    def test_a_servo_that_does_not_answer_is_named(self):
        self.bus.set_torque(True, IDS)
        self.s.silent = {4}
        with self.assertRaisesRegex(Unconfirmed, r"off not confirmed by servos \[4\]"):
            self.bus.set_torque(False, IDS)
        self.assertEqual(self.on(), [4])                        # the others did let go
        self.s.silent = {4, 5, 6, 7}                            # a broken chain
        with self.assertRaisesRegex(Unconfirmed, r"\[4, 5, 6, 7\]"):
            self.bus.set_torque(False, IDS)

    def test_a_servo_that_keeps_its_torque_is_named(self):
        self.bus.set_torque(True, IDS)
        self.s.stuck[2, 40] = 1
        with self.assertRaisesRegex(Unconfirmed, r"\[2\]"):
            self.bus.set_torque(False, IDS)

    def test_half_an_arm_gets_no_torque(self):
        self.s.stuck[6, 40] = 0
        with self.assertRaisesRegex(Unconfirmed, r"on not confirmed by servos \[6\]"):
            self.bus.set_torque(True, IDS)
        self.assertEqual(self.on(), [])

    def test_after_a_pulled_plug_torque_off_works_again(self):
        """The kit itself would refuse every packet from then on, without an error."""
        self.bus.set_torque(True, IDS)
        self.s.unplugged = True
        with self.assertRaises(OSError):
            self.bus.set_torque(False, IDS)
        self.s.unplugged = False
        self.bus.set_torque(False, IDS)
        self.assertEqual(self.on(), [])

    def test_a_late_answer_is_not_taken_for_the_next_one(self):
        self.bus.set_torque(True, IDS)
        self.s.stuck[1, 40] = 1
        old = bytes([1, 3, 0, 0])                               # "servo 1: torque 0", from an earlier question
        self.s.out = b"\xff\xff" + old + bytes([~sum(old) & 255])
        with self.assertRaisesRegex(Unconfirmed, r"\[1\]"):
            self.bus.set_torque(False, IDS)

    def test_limits_that_were_not_taken_are_an_error(self):
        for act, register in ((lambda: self.bus.set_torque_limit(.6, IDS), 49), (lambda: self.bus.set_acceleration(50, IDS), 41), (lambda: self.bus.set_goal_speed(900, IDS), 46)):
            self.s.stuck = {(3, register): 7}
            with self.assertRaisesRegex(Unconfirmed, "servo 3"):
                act()
        self.s.stuck, self.s.silent = {}, {5}
        with self.assertRaisesRegex(Unconfirmed, "servo 5"):
            self.bus.set_torque_limit(.6, IDS)

    def test_no_torque_while_a_goal_lies_far_away(self):
        self.s.memory[2][42] = 200                              # 200 ticks from where the joint stands: it would jump there
        with self.assertRaisesRegex(Unconfirmed, "jump"):
            self.bus.set_torque(True, IDS)
        self.assertEqual(self.on(), [])

    def test_a_restart_shows_in_the_next_reading(self):
        self.bus.set_torque_limit(.6, IDS)
        self.bus.set_torque(True, IDS)
        self.s.memory[5] = dict(DEFAULTS)
        r = self.bus.read_positions(IDS)
        self.assertEqual([x.id for x in r if not x.torque or x.limit != .6], [5])

    def short(self):
        """The same servos, but none of them answers the long read, so the driver takes the short one."""
        s = Servos()
        s.wide = False
        self.bus = feetech.FeetechBus()
        with mock.patch("serial.Serial", lambda *a, **k: s):
            self.bus.open("a port in memory", 1000000, IDS)
        self.s = self.bus._port.ser
        self.assertIs(self.s, s)
        self.assertEqual(self.bus.mode, "short")
        self.bus.set_torque_limit(.6, IDS), self.bus.set_acceleration(50, IDS), self.bus.set_goal_speed(560, IDS)
        self.bus.set_torque(True, IDS)

    def test_the_short_reading_shows_a_restart_too(self):
        """Position, load, volts and heat of all, and the settings of one more servo in each reading."""
        for sid in IDS:
            for before in (0, 3, 9):
                self.short()
                for _ in range(before):
                    self.assertEqual(len(self.bus.read_positions(IDS)), 7)
                self.s.memory[sid] = dict(DEFAULTS)
                bad = [n for n in range(1, 16) if any(x.id == sid and x.torque is False and x.limit == 1. for x in self.bus.read_positions(IDS))]
                self.assertLessEqual(bad[0], 8, (sid, before))
                self.assertEqual(bad[1], bad[0] + 1, (sid, before, bad))        # asked again at once: two bad readings stop the arm

    def test_a_restart_stops_the_arm_s_loop_in_both_ways_of_reading(self):
        """The loop of arm.robot on what this driver says, from the restart to the stop: at most eight readings, a third of a second."""
        for wide in (True, False):
            for sid in IDS:
                self.short()
                self.s.wide = self.bus._wide = wide
                a, bus, q0 = ready()
                a.step(command(a, q0))
                held = lambda: {x.id: x.to_json() for x in self.bus.read_positions(IDS)}
                read = a.link.read_state

                def both(ids):
                    says = held()
                    return [dict({k: v for k, v in s.items() if k not in ("torque", "limit", "acceleration", "speed")}, **{k: says[s["id"]][k] for k in ("torque", "limit", "acceleration", "speed") if k in says[s["id"]]}) for s in read(ids)]
                a.link.read_state = both
                for _ in range(9):
                    a.step(command(a, q0))
                self.s.memory[sid] = dict(DEFAULTS)
                n = []
                with self.assertRaises(api.Stopped) as e:
                    for _ in range(20):
                        n.append(1)
                        a.step(command(a, q0))
                self.assertEqual(e.exception.reason, "servo_restart")
                self.assertIn(f"servo {sid}", str(e.exception))
                self.assertLessEqual(len(n), 2 if wide else 8, (wide, sid))

    def test_goals_that_cannot_be_sent_are_an_error(self):
        self.s.unplugged = True
        with self.assertRaises(OSError):
            self.bus.write_positions({1: 2048})

    def test_gains_are_never_written(self):
        with self.assertRaises(PermissionError):
            self.bus.write_gains({})


class Guard(unittest.TestCase):
    """The config decides, not the client that connects to the bridge."""

    def config(self, port):
        return lambda: setup.check(dict(port=port, labels_read=True, base_fixed=True, profile=dict(setup.mock_profile(), calibrated=True)))

    def refused(self, why, config, *ask):
        with mock.patch.object(setup, "owner_config", config), mock.patch.object(setup, "owner_present", True), mock.patch.object(setup, "guard", lambda *a: None), \
                self.assertRaisesRegex(PermissionError, why):
            setup.guard_bus(*ask)

    def test_what_the_client_asks_for_counts_for_nothing(self):
        self.refused("says port 'mock'", self.config("mock"), "feetech-sts", "/dev/ttyACM0")
        self.refused("is not the '/dev/ttyACM0' of the config", self.config("/dev/ttyACM0"), "feetech-sts", "/dev/ttyUSB3")
        self.refused("is not the profile's", self.config("/dev/ttyACM0"), "feetech-scs", "/dev/ttyACM0")
        self.refused("only set by eye|joint check", self.config("/dev/ttyACM0"), "feetech-sts", None, True)

    def test_without_an_owner_no_driver_and_no_port(self):
        with mock.patch.object(setup, "owner_config", self.config("/dev/ttyACM0")), mock.patch.object(kit, "fingerprint", side_effect=AssertionError("the kit was opened")):
            with self.assertRaises(PermissionError):
                feetech.FeetechBus().open("/dev/ttyACM0", 1000000, IDS)

    def test_the_copied_bridge_alone_drives_nothing(self):
        """As a package of its own, outside ``arm``, it finds no guard and so opens nothing."""
        code = ("import importlib.util, sys\n"
                "if importlib.util.find_spec('serial'): sys.exit('there is a kit, so this test would not be safe')\n"
                "from bridge import drivers\n"
                "for make in (lambda: drivers.create('feetech-sts'), lambda: drivers.feetech.FeetechBus().open('/dev/ttyACM0', 1000000, [1])):\n"
                "    try: make()\n"
                "    except PermissionError as e: print('refused:', e)\n")
        out = subprocess.run([sys.executable, "-c", code], cwd=HERE, capture_output=True, text=True, timeout=60)
        self.assertEqual(out.stdout.count("refused:"), 2, out.stdout + out.stderr)


class Bridge(unittest.TestCase):
    """The bridge's own code in its own process, a mock arm on its bus."""

    def test_a_limp_mock_arm_shows_no_load_in_its_first_instant(self):
        """pkg4-fault15: two readings before the first physics step showed 0.62 of full load, and the loop refused to switch torque on."""
        world, _ = trial.scene(TEST, {}, 1, trial.nominal_sheet())
        bus = mockbridge.bus(trial.bus_spec(CONFIG, world, self.q0), clock=lambda: 5.)
        bus.open("mock", 1000000, IDS)
        for _ in range(3):
            self.assertLess(max(abs(s.load) for s in bus.read_positions(IDS)), .05)

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(prefix="arm-")
        self.addCleanup(self.tmp.cleanup)
        self.q0 = player.home(trial.kinematics("stock"))
        world, _ = trial.scene(TEST, {}, 1, trial.nominal_sheet())
        self.b = mockbridge.MockBridge(self.tmp.name, trial.bus_spec(CONFIG, world, self.q0))
        self.addCleanup(self.b.stop)

    def link(self):
        return link.Link(self.b.url, self.b.token)

    def powered(self):
        a = robot.ArmRobot(CONFIG, self.link(), trial.kinematics("stock"), tell=lambda s: None)
        a.connect()
        a.enable()
        for _ in range(5):
            a.step(command(a, self.q0))
        self.assertIsNone(mockbridge.torque_off(self.b.events()))
        return a

    def off_within(self, seconds):
        t = time.monotonic()
        while time.monotonic() - t < seconds:
            if mockbridge.torque_off(self.b.events()) is not None:
                return True
            time.sleep(.02)
        return False

    def test_one_program_at_a_time(self):
        a = self.powered()
        with self.assertRaisesRegex(Exception, "busy|another program"):
            self.link().connect_bus("mock", 1000000, a.ids, "feetech-sts")
        with self.assertRaisesRegex(link.LinkError, "one connect"):
            a.link.connect_bus("mock", 1000000, a.ids, "feetech-sts")
        a.step(command(a, self.q0))                             # the first one still has the arm
        self.assertIsNone(mockbridge.torque_off(self.b.events()))
        a.link.close()
        self.assertTrue(self.off_within(1.))                    # it leaves, the arm lets go, and the next one may come
        time.sleep(.3)
        self.link().connect_bus("mock", 1000000, a.ids, "feetech-sts")

    def test_the_end_of_the_bridge_is_the_end_of_torque(self):
        for s in (signal.SIGHUP, signal.SIGTERM, signal.SIGINT):    # terminal closed, terminated, Ctrl-C
            with self.subTest(s.name):
                self.powered()
                self.b.p.send_signal(s)
                self.b.p.wait(5.)
                self.assertIsNotNone(mockbridge.torque_off(self.b.events()))
            self.b.stop()
            self.tmp.cleanup()
            self.setUp()

    def test_torque_without_goals_does_not_last(self):
        w = self.link()
        w.connect_bus("mock", 1000000, IDS, "feetech-sts")
        w.write_targets([dict(id=s["id"], ticks=s["ticks"]) for s in w.read_state(IDS)])
        w.set_torque(True)
        self.assertTrue(self.off_within(1.2))

    def test_the_bridge_stops_by_itself(self):
        """The program that has the arm goes on sending goals and never looks at a reading."""
        for kind, why in (("volts", "low voltage"), ("restart", "servo restart")):
            with self.subTest(kind):
                a = self.powered()
                goals = [dict(id=i, ticks=int(t)) for i, t in zip(a.ids, a.sent)]
                self.b.inject(kind)
                t = time.monotonic()
                with self.assertRaises(link.LinkError) as e:
                    while time.monotonic() - t < 5.:
                        a.link.write_targets(goals)
                        time.sleep(.03)
                self.assertIn(why, str(e.exception).lower().replace("_", " "))
                self.assertIsNotNone(mockbridge.torque_off(self.b.events()))
            self.b.stop()
            self.tmp.cleanup()
            self.setUp()


class Loop(unittest.TestCase):
    stops = lambda self, *a, **k: __import__("tests.test_arm", fromlist=["Loop"]).Loop.stops(self, *a, **k)

    def after(self, reason, change, cut=True, steps=60, move=0.):
        """Power on, spoil something, and see for what reason the loop stops."""
        a, bus, q0 = ready()
        a.step(command(a, q0))
        change(a, bus)

        def go():
            for n in range(steps):
                a.step(command(a, q0 + np.array([move * min(1., n / 10.), 0., 0., 0., 0., 0.])))
        return str(self.stops(a, reason, go, cut=cut))

    def test_low_supply_voltage(self):
        self.assertIn("8.9 V", self.after("low_voltage", lambda a, bus: setattr(bus, "volts", 8.9), steps=3))

    def test_a_servo_that_restarted(self):
        said = self.after("servo_restart", lambda a, bus: bus.restart(6), steps=3)
        self.assertIn("servo 6", said)
        self.assertIn("limit 1.0 instead of 0.6", said)

    def test_a_reading_that_does_not_change(self):
        self.assertIn("servo 1 reads the same place", self.after("overload", lambda a, bus: bus.stick([1]), move=.3))

    def test_a_bridge_with_other_limits_is_not_used(self):
        a, bus, q0 = arm()
        ask = a.link.connect_bus
        a.link.connect_bus = lambda *x: (ask(*x), a.link.bridge.update(maxLoad=.9))[0]
        self.assertIn("maxLoad", str(self.stops(a, "internal", a.connect)))

    def test_a_missing_servo_and_moved_zeros(self):
        a, bus, q0 = arm()
        ask = a.link.connect_bus
        a.link.connect_bus = lambda *x: dict(servos=ask(*x)["servos"][:-1])
        self.assertIn("found servos [1, 2, 3, 4, 5, 6]", str(self.stops(a, "lost_messages", a.connect)))
        a, bus, q0 = arm()
        profile = dict(json.loads(json.dumps(CONFIG.profile)), calibrated=True)
        for j in profile["joints"]:
            j["homingOffsetRef"] = 0
        a.config = setup.check(dict(port="mock", base_fixed=True, profile=profile))
        ask2 = a.link.connect_bus
        a.link.connect_bus = lambda *x: dict(servos=[dict(s, homingOffset=340 if s["id"] == 3 else 0) for s in ask2(*x)["servos"]])
        self.assertIn("servo 3: its offset is 340 ticks and was 0", str(self.stops(a, "internal", a.connect)))

    def test_simulos_own_profile(self):
        """It names no gain for the jaw (servo 7). An example lies in robot-sim; where that is missing, ours without the entry has to do."""
        path = HERE.parent.parent.parent / "robot-sim" / "public" / "models" / "am-arm200" / "profile.json"
        profile = json.loads(path.read_text()) if path.exists() else setup.mock_profile()
        profile.get("actuatorConfig", {}).get("perJoint", {}).pop(profile["joints"][6]["jointName"], None)
        config = setup.check(dict(port="mock", base_fixed=True, profile=profile))
        world, _ = trial.scene(TEST, {}, 1, trial.nominal_sheet())
        a, bus = trial.direct(config, world, player.home(trial.kinematics("stock")))
        a.connect(), a.enable()
        self.assertTrue(np.isfinite(a.step(command(a, player.home(trial.kinematics("stock")))).q["a"]).all())
        a.close()

    def weighed(self, change=lambda bus: None, scales=None, condition=None, **options):
        """A try up to the end of the weighing, and further if that let it pass -> (its result, the robot, what the owner read, the log's rows)"""
        a, bus, q0 = arm(condition)
        bus.hand = True
        a.config.profile["loadScale"] = scales or {}
        self.addCleanup(a.config.profile.pop, "loadScale", None)
        change(bus)
        at = AT if not options else trial.place(dict(object="spoon", pick="P5", goal="P8", turn=90), trial.nominal_sheet())
        with tempfile.TemporaryDirectory() as tmp, Owner_s_hands(a, **{"\a***_THE_ARM_HOLDS": b" ", "\a***_STAY_AWAY": b" "}) as owner, contextlib.redirect_stdout(io.StringIO()):
            why, c, told, went = run.real_try(a, TEST, trial.nominal_sheet(), at, tmp, "x", ask=lambda s: "no phone" if "film" in s else "", options=options)
            aside = list(Path(tmp).glob("not-started/*.jsonl"))
            rows = record.read_stream(aside[0] if aside else Path(tmp) / "x.jsonl")
        self.assertFalse(bus.on)
        self.assertEqual(len(aside), int(not went))
        return (why, went), a, " ".join(owner.said), rows

    def test_the_arm_weighs_itself_before_it_goes_near_anything(self):
        """A load reading of half its size has always been half. It shows in the first seconds of a session, with nothing in the jaw, and the arm holds still. But a load that does not fit the pose may also mean that
        the pose is wrong (a horn that slipped, arm/results/words.json), so nobody is sent to it."""
        half = {str(i): .5 for i in range(1, 8)}
        for name, scaled, said in (("all", .5, "servo 2"), ("servo 2", {2: .5}, "servo 2"), ("servo 3", {3: .5}, "servo 3"), ("servo 5", {5: .5}, "servo 5"), ("servo 5 twice", {5: 2.}, "servo 5")):
            with self.subTest(name):
                end, a, words, rows = self.weighed(lambda b: setattr(b, "scaled", scaled), {str(i): 1. for i in (2, 3, 4, 5)})
                self.assertEqual((end, a.why[2]), (("bad_reading", False), True), a.why)
                self.assertIn(run.AWAY + "the arm has weighed itself, and " + said, words)
                self.assertNotIn("WAITS FOR YOU", words)
                self.assertIsNotNone(a.held_at)
                self.assertEqual({r["name"] for r in rows if r["kind"] == "event"} - {"stop"}, {"weighed", "holding still"})
        for name, change, scales in (("a good arm", lambda b: None, {str(i): 1. for i in (2, 3, 4, 5)}), ("one whose servos all say half, as at its calibration", lambda b: setattr(b, "scaled", .5), half),
                                     ("the first time, with nothing to compare", lambda b: setattr(b, "scaled", .5), {})):
            with self.subTest(name):
                end, a, words, rows = self.weighed(change, scales, dict(load_noise=.05))
                self.assertEqual(end, ("done", True), a.why)
                self.assertNotIn("HOLDS STILL", words)
        end, a, words, _ = self.weighed(lambda b: setattr(b, "unloaded", True))
        self.assertEqual(end, ("bad_reading", False), a.why)
        self.assertIn("no load reading has changed", words)
        self.assertEqual(self.weighed(feel=True)[0], ("done", True))


class Terminal(unittest.TestCase):
    """What the owner sees and what the arm does when a run ends in some other way than planned."""

    def run_with(self, keys={}, spoil=None, hand=True, as_the_torque_comes=None):
        a, bus, q0 = arm()
        bus.hand = hand
        enable = a.enable
        a.enable = lambda: (enable(), as_the_torque_comes and as_the_torque_comes(bus))
        c = player.make(AT, a.spec, a.kin)
        seen = dict(steps=0)
        step = c.step

        def one(reading):
            seen["steps"] += 1
            if spoil and seen["steps"] == 60:
                spoil(owner)
            return step(reading)
        c.step = one
        with tempfile.TemporaryDirectory() as tmp, Owner_s_hands(a, **keys) as owner, contextlib.redirect_stdout(io.StringIO()) as out:
            broke = None
            try:
                why, told, went = run.watched(a, c, q0, tmp, "p-block-00", ask=lambda s: "no phone" if "film" in s else "", controller="arm.player", test=TEST, sheet=trial.nominal_sheet())
            except BaseException as e:
                broke, why, went = e, a.why[0], None
            files = sorted(str(p.relative_to(tmp)) for p in Path(tmp).rglob("*.jsonl"))
        self.assertFalse(bus.on)
        self.assertEqual(a.why[2], True)
        self.assertNotIn("The motion is over", " ".join(owner.said))
        self.assertNotIn("Finished", " ".join(owner.said) + out.getvalue())
        self.assertIn("Torque off is confirmed", " ".join(owner.said[-2:]))
        return argparse.Namespace(why=why, went=went, broke=broke, files=files, said=owner.said, arm=a, bus=bus, steps=seen["steps"], out=out.getvalue())

    def test_ctrl_c_and_every_other_key_stop_the_motion(self):
        for key in (b"\x03", b"\x1a", b"\x13", b"\x1c", b"\n", b"x"):       # Ctrl-C, Ctrl-Z, Ctrl-S, Ctrl-\\, Enter, a letter
            r = self.run_with(spoil=lambda owner: (owner.press(key), time.sleep(.15)))
            self.assertEqual((r.why, r.went, r.broke, r.files), ("owner_key", True, None, ["p-block-00.jsonl"]), key)

    def test_an_error_in_the_controller(self):
        def spoil(owner):
            raise ZeroDivisionError("a mistake")
        r = self.run_with(spoil=spoil)
        self.assertIsInstance(r.broke, ZeroDivisionError)       # it is not hidden, and the program ends
        self.assertEqual((r.why, r.files), ("internal", ["p-block-00.jsonl"]))
        self.assertIn("a mistake", r.arm.why[1])

    def test_a_full_disk(self):
        def full(*_, **__):
            raise OSError(errno.ENOSPC, "No space left on device")
        patches = []

        def spoil(owner):
            patches.append(mock.patch.object(record.Stream, "write", full, create=True) if hasattr(record.Stream, "write") else mock.patch.object(trial.ArmStream, "flush", full))
            patches[-1].start()
        try:
            r = self.run_with(spoil=spoil)
        finally:
            [p.stop() for p in patches]
        self.assertIsInstance(r.broke, OSError)
        self.assertIn("No space left", r.arm.why[1])

    def test_a_key_other_than_enter_while_the_arm_is_held(self):
        r = self.run_with(keys={"Torque_is_on": b"q"})
        self.assertEqual((r.why, r.went, r.steps), ("owner_key", False, 0))
        self.assertEqual([f.split("/")[0] for f in r.files], ["not-started"])      # no try, and its id stays free

    def test_the_arm_waits_until_the_owner_has_let_go(self):
        a, bus, q0 = arm()
        bus.hand = True
        c = player.make(AT, a.spec, a.kin)
        with Owner_s_hands(a, Enter_starts_the_motion_now=b"") as owner, stopkey(a) as keys:
            a.connect()
            h = run.Held(c, a, keys, q0)
            a.enable()
            r, began = a.reading, a.reading.q["a"].copy()
            for _ in range(400):                                # ten seconds
                r = a.step(h.step(r))
            self.assertEqual((h.stage, h.went), ("hold", False))
            self.assertLess(float(np.abs(r.q["a"] - began).max()), .02)
            owner.press(b"\n")
            time.sleep(.15)
            for _ in range(900):
                r = a.step(h.step(r))
                if h.went:
                    break
            self.assertTrue(h.went)
            a.stop("owner_key")

    def test_an_enter_too_early_starts_nothing(self):
        """Two Enters after the one that brought the torque on, 0.15 s and 1 s later, while the hand is still on the arm. (The separate check of 25 December 2026 started a whole try with either.)"""
        for early in ((.15,), (1.,), (.15, 1.), (4.9, 9.)):
            with self.subTest(early):
                a, bus, q0 = arm()
                bus.hand = True
                c = player.make(AT, a.spec, a.kin)
                with Owner_s_hands(a, Enter_starts_the_motion_now=b"") as owner, stopkey(a) as keys:
                    a.connect()
                    h = run.Held(c, a, keys, q0)
                    a.enable()
                    r = a.step(h.step(a.reading))
                    on, began, todo, cue = a.clock(), r.q["a"].copy(), list(early), None
                    while cue is None:
                        if todo and a.clock() - on >= todo[0]:
                            todo.pop(0), owner.press(b"\n"), self.assertTrue(keys.enter.wait(5.))
                        r = a.step(h.step(r))
                        self.assertEqual((h.stage, a.state), ("hold", "enabled"))
                        cue = a.clock() - on if owner.said[-1].strip().startswith("Enter starts the motion now") else None
                    self.assertEqual(sum("Too early: let go first, go back to YOUR PLACE, then press Enter" in x for x in owner.said), len(early))
                    self.assertTrue(early[-1] + run.LET_GO_S <= cue < early[-1] + run.LET_GO_S + .2, cue)          # it counts from the last Enter that came too early
                    self.assertLess(float(np.abs(r.q["a"] - began).max()), .02)
                    owner.press(b"\n"), time.sleep(.12)
                    for _ in range(3):
                        r = a.step(h.step(r))
                    self.assertIn(h.stage, ("to start", "weigh"))       # it was put down exactly there
                    owner.press(b"\n"), time.sleep(.12)            # from now on Enter is a key like any other
                    with self.assertRaises(api.Stopped) as s:
                        a.step(h.step(r))
                self.assertEqual((s.exception.reason, s.exception.torque_cut, bus.on), ("owner_key", True, False))

    def test_any_other_key_before_enter_counts(self):
        """Also after an Enter that came too early"""
        r = self.run_with(keys={"Torque_is_on": b"\n", "Too_early": b"q"})
        self.assertEqual((r.why, r.went, r.steps), ("owner_key", False, 0))
        self.assertEqual(sum("Too early" in x for x in r.said), 1)

    def test_enter_held_down_never_starts_the_motion(self):
        """A key held down comes about 30 times per second. The arm holds itself for as long as that lasts, the screen says so once, and Enter counts LET_GO_S after the key was let go. Two in one round of the program
        are no Enter alone and stop the arm: it falls into the hand that is still on it."""
        a, bus, q0 = arm()
        bus.hand = True
        c = player.make(AT, a.spec, a.kin)
        with Owner_s_hands(a, Enter_starts_the_motion_now=b"") as owner, stopkey(a) as keys:
            a.connect()
            h = run.Held(c, a, keys, q0)
            a.enable()
            r = a.step(h.step(a.reading))
            for _ in range(160):                                # 6.4 s, longer than LET_GO_S
                owner.press(b"\n")
                self.assertTrue(keys.enter.wait(5.))            # its thread has read it
                r = a.step(h.step(r))
                self.assertEqual((h.stage, a.state), ("hold", "enabled"))
            self.assertEqual([sum(x.strip().startswith(y) for x in owner.said) for y in ("Too early", "Enter starts")], [1, 0])
            t = a.clock()
            while not h.counts:
                r = a.step(h.step(r))
            self.assertTrue(run.LET_GO_S - .1 < a.clock() - t < run.LET_GO_S + .1)
            owner.press(b"\n\n"), time.sleep(.12)
            with self.assertRaises(api.Stopped) as s:
                a.step(h.step(r))
        self.assertEqual((s.exception.reason, s.exception.torque_cut, h.stage), ("owner_key", True, "hold"))

    def test_the_look_behind_the_base_comes_before_the_torque(self):
        """What the screen says, in this order: look from YOUR PLACE, take the arm, torque, let go. Nothing with torque on sends anybody's eyes or hands over the arm."""
        a, bus, q0 = arm()
        bus.hand = True
        out = []
        with tempfile.TemporaryDirectory() as tmp, Owner_s_hands(a, Enter_starts_the_motion_now=b"q") as owner, mock.patch("builtins.print", lambda *x, **_: owner.said.append(" ".join(map(str, x)))):
            run.watched(a, player.make(AT, a.spec, a.kin), q0, tmp, "p-block-00", ask=lambda s: "no phone" if "film" in s else "", controller="arm.player", test=TEST, sheet=trial.nominal_sheet())
        text = "\n".join(owner.said)
        order = [text.index(x) for x in ("look from YOUR PLACE: is anybody or anything BEHIND the base", "never lean over it or walk round it to look", "Take it by the forearm with one hand, fingers out of the joints and the jaw", "THERE", "Go on holding it by the forearm", "Torque is on", "go back to YOUR PLACE", "Enter starts the motion now")]
        self.assertEqual(order, sorted(order))
        self.assertNotRegex(text[text.index("Torque is on"):], r"(?i)\blook|behind")

    def doubted(self, stage, s, change, comes=21., limits={}, **keys):
        """A whole try as the owner starts it. ``change`` (arm, bus) spoils something s seconds after this stage of run.Held began, and nobody presses a key when the arm holds still, unless ``keys`` say so.
        -> arm, bus, what the screen said from then on, or None if the torque was cut at once, and what was seen on the way"""
        a, bus, q0 = arm()
        a.limits = dataclasses.replace(a.limits, **limits)
        bus.hand = "start"                                      # somebody holds the arm until the torque comes on, and nobody catches it later
        bus.d.qpos[bus.qa[:6]] += .1                            # so that "to start" takes a while
        c, seen = player.make(AT, a.spec, a.kin), dict(t=None, done=False, really=[])
        step, watch_ = run.Held.step, bus.watch

        def one(h, r):
            out = step(h, r)
            if h.stage == stage:
                seen["t"] = r.t if seen["t"] is None else seen["t"]
                if r.t - seen["t"] >= s and not seen["done"]:
                    seen["done"] = True
                    change(a, bus)
            seen["far"] = float(np.abs(r.q["a"] - q0).max())
            return out

        def watching():
            watch_()
            if a.held_at is not None and bus.on:
                seen["really"].append(run.in_front(a, bus.d.qpos[bus.qa[:6]]))         # by the simulator's own joint angles
        bus.watch = watching
        with tempfile.TemporaryDirectory() as tmp, Owner_s_hands(a, **keys) as owner, mock.patch.object(run.Held, "step", one), contextlib.redirect_stdout(io.StringIO()):
            a.comes = comes
            seen["why"], _, _ = run.watched(a, c, q0, tmp, "p-block-00", ask=lambda s: "no phone" if "film" in s else "", controller="arm.player", test=TEST, sheet=trial.nominal_sheet())
        self.assertTrue(seen["done"])
        self.assertEqual((a.why[2], bus.on), (True, False))
        at = next((i for i, x in enumerate(owner.said) if "HOLDS STILL" in x), None)
        self.assertEqual(at is None, a.held_at is None)
        return a, bus, None if at is None else "\n".join(owner.said[at:]), seen

    COMES = ("Do not go to it yet: in three seconds the screen says whether a hand may come", "Look first, from YOUR PLACE: if its hand is not in front of the base, or it jumped, stay away and press any key", "from its RIGHT side only", "never leaning over it",
             "It waits for 18 seconds. Go to it now, within half a minute",
             "Still waiting for your hand: 10 seconds left.")
    STAYS = ("Do not go to it and do not take hold of it", "From YOUR PLACE press any key", "perhaps BACKWARDS", "It waits for 21 seconds. Press a key now, from YOUR PLACE.", "STAY AWAY and press any key. 20 seconds left.",
             "10 seconds left, then it lets go by itself and falls, perhaps BACKWARDS")

    def orders(self, said, away):
        """The first message, the countdown and the last word all say the same. A hand is asked for after the arm has checked itself"""
        self.assertEqual(run.AWAY in said, away, said)
        self.assertEqual(run.HOLDS in said, not away, said)
        self.assertEqual(said.startswith(run.CHECKS), not away, said)
        for there in self.STAYS if away else self.COMES:
            self.assertIn(there, said)
        for gone in ("Take hold", "Come to it", "come to it", "Go to it now", "waiting for your hand", "into your hand", "WAITS FOR YOU") if away else ("STAY AWAY", "from the side", "BACKWARDS"):
            self.assertNotIn(gone, said)

    def test_where_the_hand_goes_when_the_arm_holds_still(self):
        """A thermometer dies at every stage of a try. Folded back, on the way there or not yet back, the owner stays away; everywhere else they come from the right, but not
        in the first second after the torque, when no encoder has proved yet that it lives."""
        for stage, s, away in (("hold", .5, True), ("hold", 2.5, False), ("to start", .1, False), ("weigh", 1., False), ("lean back", .6, True), ("lean back", 2., True), ("weigh again", 1., True), ("back", .5, True), ("back", 2., True), ("go", 1., False)):
            with self.subTest(f"{stage} {s}"):
                a, bus, said, seen = self.doubted(stage, s, lambda a, b: setattr(b, "cold", {3}))
                self.assertEqual((seen["why"], a.rule), ("bad_reading", "thermometer"))
                self.assertIn("servos [3] say they are colder than 5 C", said)
                self.orders(said, away)
                if stage not in ("hold", "go"):
                    self.assertEqual(seen["far"] > .15, away, seen)     # the words fit the pose
                self.assertTrue(away or all(seen["really"]))
                self.assertIn("No key came for 21 seconds, so it let go by itself", said)

    def test_one_enter_lets_go_of_an_arm_in_doubt(self):
        """Until the motion begins Enter alone means "go on", and nothing took that back when a doubt came: the screen said "press any key", the first Enter did nothing, and the torque stayed on without a word. (Separate check
        of 25 December 2026, in a real terminal.) Here one Enter is pressed, once the screen has asked for a key: before Enter counts, after one that came too early, and once it counts."""
        cold, stuck, odd = lambda a, b: setattr(b, "cold", {3}), lambda a, b: b.stick([3]), lambda a, b: a.trip("weighed", "a made-up doubt")      # by then a stuck encoder is known and cuts at once
        for s, change, says, early in ((.5, cold, run.AWAY, b""), (3., cold, run.CHECKS, b"\n"), (6., cold, run.CHECKS, b""), (6., cold, run.HOLDS, b""), (.1, stuck, run.AWAY, b""), (.5, stuck, run.AWAY, b"\n"), (6., odd, run.AWAY, b"")):
            with self.subTest(f"{says[5:30]} {s} s {early}"):
                a, bus, said, seen = self.doubted("hold", s, change, limits=self.LATE if change is stuck else {}, **{says: b"\n", "Torque is on": early, "Enter starts the motion now": b""})
                self.assertTrue(said.startswith(run.CHECKS if says == run.HOLDS else says), said)
                self.assertLess(a.stopped_at - a.held_at, .2 + run.CHECK_S * (says == run.HOLDS))
                self.assertEqual(run.HOLDS in said, says == run.HOLDS)
                self.assertEqual((seen["why"], a.why[2], bus.on), ("bad_reading", True, False))
                self.assertIn("Torque off is confirmed", said)
                self.assertNotIn("No key came", said)

    def test_dead_load_readings_in_front_of_the_base(self):
        """No load stop works then, but every joint still tells its place: a hand is asked for, as with a dead thermometer"""
        for stage, s in (("hold", 2.), ("weigh", 1.), ("go", 1.)):
            with self.subTest(f"{stage} {s}"):
                a, bus, said, seen = self.doubted(stage, s, lambda a, b: setattr(b, "unloaded", True))
                self.assertEqual((seen["why"], a.rule), ("bad_reading", "same"))
                self.orders(said, False)
                self.assertTrue(seen["really"] and all(seen["really"]))

    LATE = dict(lone=np.inf)                                    # robot.Limits as they were before a joint that stands still alone was known within 1 s

    def test_an_encoder_that_freezes_alone_is_known_sooner(self):
        """Since 26 December 2026: whichever it is, the torque goes within 3 s, without a doubt in between that could send somebody to the arm. The elbow has turned by about 80 degrees by then, before by 125"""
        for servo in range(1, 7):
            for s in (.1, .5):
                with self.subTest(f"servo {servo}, {s} s"):
                    a, bus, said, seen = self.doubted("hold", s, lambda a, b: b.stick([servo]))
                    self.assertEqual((robot.RULES[a.rule][0], said), ("cut", None), a.why)
                    self.assertLess(a.stopped_at - seen["t"], 3. + s)

    def test_an_encoder_that_freezes_as_the_torque_comes_on(self):
        """If no rule knew it for what it is, its servo would run away with the joint. (The separate check of 25 December 2026: the elbow folds the arm back over its base in 1.3
        to 3.7 s, "a load reading is not to be trusted", and the screen sent the owner there in 50 of 58 runs.) Whatever the program makes of it, nobody is told to come."""
        folded = 0
        for servo in range(1, 7):
            for s in (.1, .5):
                with self.subTest(f"servo {servo}, {s} s"):
                    a, bus, said, seen = self.doubted("hold", s, lambda a, b: b.stick([servo]), limits=self.LATE)
                    if said is None:
                        self.assertEqual(robot.RULES[a.rule][0], "cut", a.why)
                        self.assertNotEqual(servo, 3)               # else this test no longer tests what it is for
                        continue
                    self.assertIn("is as far behind its goal as at load", a.doubt[1])
                    if a.rule == "lying":
                        self.orders(said, True)
                    else:                                       # while it held still another rule cut the torque, before the countdown was over
                        self.assertTrue(robot.RULES[a.rule][0] == "cut" and run.AWAY in said and run.HOLDS not in said, a.why)
                    folded += servo == 3 and not any(seen["really"][-20:])
        self.assertEqual(folded, 2)                                 # and there the hand really is not in front of the base

    def test_two_faults_in_the_first_seconds(self):
        """A dead thermometer and a stuck encoder within 1.5 s of each other, the first of them within two seconds after the torque, in both orders; the load readings and an encoder; and a whole servo that loses place,
        temperature and load at once, then and later. (Both separate checks of 25 December 2026: the screen asked for a hand 0.5 s after the torque, and the arm then ran off.)"""
        def cold(b, j):
            b.cold = {*b.cold, j}

        def servo(b, j):
            b.stick([j]), cold(b, j)
            b.scaled = {j: 0.}

        def pair(first, then, gap):
            def change(a, b):
                t, advance, todo = a.clock(), b.advance, [then]
                first(b)

                def on():
                    if todo and a.clock() - t >= gap:
                        todo.pop()(b)
                    advance()
                b.advance = on
            return change
        r, held, cases = np.random.default_rng(14), 0, []
        for n in range(24):
            i, j, s, gap = int(r.integers(1, 8)), int(r.integers(1, 7)), float(r.uniform(0., 2.)), float(r.uniform(0., 1.5))
            stick, quiet = lambda b, j=j: b.stick([j]), (lambda b, i=i: cold(b, i)) if n % 4 < 2 else lambda b: setattr(b, "unloaded", True)
            cases.append((f"pair {n}: servos {i} and {j}, {s:.2f} s and {gap:.2f} later", s, pair(*((quiet, stick) if n % 2 else (stick, quiet)), gap)))
        for j in range(1, 7):
            cases += [(f"servo {j} at {s:.2f} s", s, lambda a, b, j=j: servo(b, j)) for s in (*r.uniform(0., 2., 2), r.uniform(2., 5.))]
        for name, s, change in cases:
            with self.subTest(name):
                a, bus, said, seen = self.doubted("hold", s, change)
                self.assertTrue(seen["done"])
                self.assertEqual(a.why[2], True)
                self.assertNotIn(a.why[0], ("owner_key", "done"))
                held += said is not None
                for gone in (run.HOLDS, "WAITS FOR YOU", "Go to it now", "Come to it", "come to it", "Take hold", "into your hand"):
                    self.assertNotIn(gone, said or "")
        self.assertGreater(held, 24)                                # else hardly any of them says anything here
        self.assertGreater(run.CHECK_S, max(.4 + .1, 1.5) + robot.Limits().frozen[2] + 4 * robot.Limits().cycle_s[1])       # rest and the trembling begins, or the gap; then the longest that arm/robot.py waits for a sign of life

    def test_an_encoder_that_is_stuck_before_the_torque(self):
        """It shows nothing while the arm holds itself, and the servo runs away once the arm moves. The owner moves the limp arm anyway: a reading that does not change then keeps the torque off, and the screen
        names the joint. After the key nobody is told to try again."""
        for j in range(1, 7):
            for sits in (False, True):                              # it says the right place by chance, or the place where the arm lay
                with self.subTest(f"servo {j}, stuck {'at the start pose' if sits else 'where the arm lay'}"):
                    a, bus, q0 = arm()
                    bus.hand = True
                    way = r"\w[^;]* a little and back" if sits or abs(mockbridge.LIES[j - 1]) < run.ROUGHLY else r"\w[^;]* by \d+ degrees"
                    asked = []
                    if not sits:
                        lay = bus.d.qpos[bus.qa[j - 1]] + mockbridge.LIES[j - 1]
                        bus.stick([j]), bus.stuck.update({j - 1: lay})
                    else:
                        bus.stick([j])
                    with tempfile.TemporaryDirectory() as tmp, Owner_s_hands(a, THERE=b"") as owner, contextlib.redirect_stdout(io.StringIO()):
                        wait, n = a.sleep, []

                        def sleep(s):
                            n.append(1)
                            if len(n) in (20, 40):
                                owner.press(b"\n" if len(n) == 20 else b"x"), time.sleep(.12)       # Enter brings no torque either
                            self.assertLess(len(n), 60)
                            wait(s)
                        a.sleep = sleep
                        with self.assertRaises(setup.Refused) as end:
                            run.owner_try(lambda: contextlib.nullcontext(a), "x", "block", 0, TEST, trial.nominal_sheet(), {}, Path(tmp), "x", ask=lambda s: asked.append(s) or "none")
                        log = record.read_stream(next(Path(tmp).glob("not-started/*.jsonl")))
                    self.assertNotIn("THERE", " ".join(owner.said))
                    self.assertRegex([x for x in owner.said if "Stopped" not in x][-1], rf"^  {way}[^;]* \(servo {j} has not shown yet that its place is read\. If you did move that joint and this line stays, press any key\)$")
                    self.assertFalse(bus.on or any(r["kind"] in ("cmd", "read") for r in log))
                    self.assertEqual((a.why[0], a.why[2]), ("bad_reading", True))
                    self.assertRegex(str(end.exception), rf"^The motion never began \(bad_reading: servo {j} read the same place from the start on.*so this is no try and x stays free\.\n{re.escape(run.SHOW)}$")
                    self.assertEqual(log[-1]["again"], False)

    def test_a_healthy_arm_that_is_lifted_needs_nothing_more(self):
        """The way from where it lay to the start pose has moved every joint. An arm that somebody holds in the start pose already is moved a little first; and an arm that nobody has touched asks for no more than its way."""
        a, bus, q0 = arm()
        bus.hand = True
        with Owner_s_hands(a, THERE=b"\n") as owner, stopkey(a) as keys:
            a.connect()
            run.guide(a, q0, keys, owner.tell)
        self.assertRegex(owner.said[-1], "^  THERE")
        self.assertNotIn("a little and back", " ".join(owner.said))
        self.assertNotIn("has not shown yet", " ".join(owner.said))
        a, bus, q0 = arm()
        bus.hand = True
        with Owner_s_hands(a, THERE=b"\n") as owner, stopkey(a) as keys:
            a.connect()
            wait, n = a.sleep, []

            def sleep(s):
                n.append(1)
                self.assertLess(len(n), 40)
                if 10 <= len(n) < 16:                               # one joint after the other
                    bus.d.qpos[bus.qa[len(n) - 10]] += .03
                    bus.power(False)
                wait(s)
            a.sleep = sleep
            owner.unlifted(a, q0, keys, owner.tell)
            self.assertGreaterEqual(len(n), 15)
        self.assertEqual(owner.said[0], "  move every joint of the arm a little and back")
        self.assertEqual([len(re.findall(r"a little and back", x)) for x in owner.said[1:]], [5, 4, 3, 2, 1, 0])
        self.assertRegex(owner.said[1], r"\(servo 2, 3, 4, 5 and 6 has not shown yet")
        self.assertRegex(owner.said[-1], "^  THERE")

    def slow_motion(self, change=None, stage=None, s=0., ask=lambda text: "", before=lambda a, bus: None, step=None, **keys):
        """Step 8 as the owner types it, on an arm on made-up time. -> the last three lines of the screen, the robot, how arm.fit reads the folder"""
        a, bus, q0 = arm()
        bus.hand = "start"
        before(a, bus)
        begun, one = [], run.Held.step

        def spoiled(h, r):
            out = step(h, r, one) if step else one(h, r)
            if change and h.stage == stage and a.held_at is None:
                begun.append(r.t)
                if r.t - begun[0] >= s:
                    change(a, bus)
            return out
        with tempfile.TemporaryDirectory() as tmp, Owner_s_hands(a, **keys) as owner, mock.patch.object(run.Held, "step", spoiled), mock.patch.object(run, "owner_arm", lambda *_: contextlib.nullcontext(a)), \
                mock.patch("sys.argv", ["", "excite", tmp]), mock.patch("builtins.input", ask), contextlib.redirect_stdout(io.StringIO()) as out, contextlib.redirect_stderr(io.StringIO()) as err:
            try:
                calibrate.main()
                end = ""
            except SystemExit as e:
                end = str(e)
            fault = fit.stopped(Path(tmp))
        self.assertFalse(bus.on)
        return (out.getvalue() + err.getvalue() + end).strip().splitlines()[-3:], a, fault

    def test_the_last_line_of_the_slow_motion(self):
        """Step 8. "Run it again" stands only after a stop by the owner's own key; after every other stop, before the motion has begun or later, stands what the red box of the page says. (Second separate check of 25 December
        2026: after a dead encoder the last line said "Run it again", and the arm ran off.)"""
        cold, half, stuck = lambda a, b: setattr(b, "cold", {3}), lambda a, b: setattr(b, "scaled", .4), lambda a, b: b.stick([2])

        def at_the_end(h, r, one):
            """The whole motion, but a short one. Then the thermometer dies"""
            if h.went:
                h.arm.link.t.bus.cold = {3}
                h.inner.outcome = "finished"
                return None
            return one(h, r)
        known = lambda a, b: (a.config.profile.update(loadScale={str(i): 1. for i in range(1, 8)}), self.addCleanup(a.config.profile.pop, "loadScale", None))
        for name, says, more in (
                ("a dead thermometer while the arm is held", r"^The motion never began\. Stopped by bad_reading: servos \[3\] say they are colder", dict(change=cold, stage="hold", s=3.)),
                ("the same, let go by a key", r"^The motion never began\. Stopped by bad_reading: servos \[3\] say they are colder", {"change": cold, "stage": "hold", "s": 3., run.CHECKS: b"x"}),
                ("a wrong load scale", r"^The arm was stopped while it weighed itself, before the motion itself\. Stopped by bad_reading: the arm has weighed itself, and servo 2 reports", dict(change=half, stage="hold", s=1., before=known)),
                ("a stuck encoder on the way back over the base", r"^The arm was stopped while it weighed itself, before the motion itself\. Stopped by overload: servo 2 ", dict(change=stuck, stage="lean back", s=.5)),
                ("a dead thermometer in the motion", r"^The motion broke off\. Stopped by bad_reading: servos \[3\] say they are colder", dict(change=cold, stage="go", s=2.)),
                ("a stuck encoder in the motion", r"^The motion broke off\. Stopped by overload: servo 2 ", dict(change=stuck, stage="go", s=2.)),
                ("a dead thermometer while the arm waits for the hand at the end", r"^The motion is complete\. Stopped by bad_reading: servos \[3\] say they are colder", {"step": at_the_end, "The motion is over": b""}),
                ("a cold servo before the torque", r"^Stopped: bad_reading: servos \[3\] say they are colder.*Torque off confirmed: True\.$", dict(before=lambda a, b: setattr(b, "cold", {3})))):
            with self.subTest(name):
                lines, a, fault = self.slow_motion(**more)
                self.assertRegex(lines[-2], says)
                self.assertEqual(lines[-1], run.SHOW)
                self.assertNotIn("Run it again", " ".join(lines))
                if "before the torque" not in name:
                    self.assertIn(fault.split(": ", 1)[1], lines[-2])        # arm.fit does not send anybody to the slow motion either
        for name, says, keys in (("before the motion", "The motion never began. Run it again.", {"Torque is on": b"x"}), ("before the torque", "The motion never began. Run it again.", {"swing the whole arm": b"x"}),
                                 ("in the motion", "The motion broke off. Run it again.", dict(change=lambda a, b: a.fail("owner_key", "stop key"), stage="go", s=2.))):
            with self.subTest(name):
                lines, a, fault = self.slow_motion(**keys)
                self.assertEqual((lines[-1], a.why[0], fault), (says, "owner_key", None))

        def key(a, b):
            a.trip("thermometer", "a made-up doubt")
            a.key()
            a.fail("owner_key", "stop key")
        lines, a, fault = self.slow_motion(change=key, stage="hold", s=1.)      # a key in the very moment of a doubt, before the arm has said so
        self.assertEqual(lines[-2:], ["The motion never began. Stopped by bad_reading: a made-up doubt.", run.SHOW])

        def broken(h, r, one):
            raise ZeroDivisionError("a mistake")
        lines, a, fault = self.slow_motion(step=broken)
        self.assertEqual(lines[-2:], ["ZeroDivisionError: a mistake", run.SHOW])
        self.assertIn("a mistake", fault)

    def test_the_last_line_of_a_try(self):
        """Steps 10 and 11. After a stop that was not the owner's own key, and after a doubt while the arm waited at the end for a hand, there is no next try."""
        for name, r, ends in (("own key", dict(stop="owner_key", again=True, sentence="owner_key: stop key"), "did not work"), ("a rule", dict(stop="overload", again=False, sentence="overload: servo 2 reads the same place"), run.SHOW),
                              ("a doubt at the very end", dict(stop="done", again=False, sentence="bad_reading: servos [3] say they are colder"), run.SHOW)):
            with self.subTest(name), mock.patch.object(run, "next_try", side_effect=[dict(delivered=False, cause="none", metrics=r), None]), mock.patch.object(run, "forecast"), \
                    mock.patch.object(run.predict, "check", return_value={}), mock.patch.object(run.setup, "guard"), mock.patch.object(run.setup, "owner_config", return_value=argparse.Namespace(source="real")), \
                    mock.patch("sys.argv", ["", "try", "--prediction", "x", "--object", "block"]), mock.patch("builtins.input", mock.Mock(side_effect=AssertionError("no next try"))), contextlib.redirect_stdout(io.StringIO()) as out:
                run.main()
                self.assertTrue(out.getvalue().strip().splitlines()[-1].strip().startswith(ends), out.getvalue())
                if ends == run.SHOW:
                    self.assertIn(r["sentence"], out.getvalue().strip().splitlines()[-2])
        for stop, ends in ((api.Stopped("lost_messages", "servos [3] do not answer, or not in full", True), run.SHOW), (api.Stopped("disconnect", "another program controls the arm", True), run.LATER.strip())):
            with mock.patch.object(run, "next_try", side_effect=stop), mock.patch.object(run, "forecast"), mock.patch.object(run.predict, "check", return_value={}), mock.patch.object(run.setup, "guard"), \
                    mock.patch.object(run.setup, "owner_config", return_value=argparse.Namespace(source="real")), mock.patch("sys.argv", ["", "try", "--prediction", "x", "--object", "block"]), self.assertRaises(setup.Refused) as e:
                run.main()
            self.assertTrue(str(e.exception).endswith(ends), e.exception)
            self.assertIn(stop.detail, str(e.exception))
        a, bus, q0 = ready()
        a.stop("owner_key", "stop key")
        self.assertTrue(run.again(a, "owner_key"))
        for why, doubt, after, fine in ((("owner_key", "", True), None, "owner_key", True), (("owner_key", "", False), None, "owner_key", False), (("owner_key", "", None), None, "owner_key", False), (("owner_key", "", True), ("bad_reading", "x"), "owner_key", False),
                                        (("owner_key", "", True), None, "done", True), (("overload", "it was held", True), None, "done", True), (("overload", "", True), None, "overload", False), (("bad_reading", "x", True), ("bad_reading", "x"), "done", False),
                                        *(((k, "", True), None, k, False) for k in ("overtemp", "lost_messages", "bus_error", "bus_hang", "disconnect", "low_voltage", "servo_restart", "joint_limit", "deadman", "bad_reading", "internal"))):
            a.why, a.doubt = why, doubt
            self.assertEqual(run.again(a, after), fine, (why, doubt, after))

    def test_the_fit_sends_nobody_back_to_an_arm_in_doubt(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder / "not-started").mkdir()

            def log(path, at, **end):
                rows = [dict(format=record.STREAM, kind="header", started_at=at), dict(kind="end", t=1., outcome="stopped", **end)]
                (folder / path).write_text("".join(json.dumps(r) + "\n" for r in rows))
            self.assertIsNone(fit.stopped(folder))
            log("a-excite-00.jsonl", "2027-01-02T10:00", stop="owner_key", again=True, sentence="owner_key: stop key")
            self.assertIsNone(fit.stopped(folder))
            log("not-started/a-excite-01-120000.jsonl", "2027-01-02T11:00", stop="bad_reading", again=False, sentence="bad_reading: servo 3 is cold")
            self.assertEqual(fit.stopped(folder), "bad_reading: servo 3 is cold")
            log("a-excite-01.jsonl", "2027-01-02T12:00", stop="done", again=True, sentence="owner_key: stop key")
            self.assertIsNone(fit.stopped(folder))

    def test_a_doubt_that_nobody_thought_of(self):
        """A hand comes only for the doubts of a list. Every other one keeps it away: one that has no name in it, one without any name, and one that arm/robot.py knows today."""
        self.assertLess(set(run.HAND), {k for k, (does, *_) in robot.RULES.items() if does == "hold"})
        for name, change in (("a new rule", lambda a, b: a.trip("smell", "the arm smells of burning")), ("no rule at all", lambda a, b: setattr(a, "doubt", ("bad_reading", "nobody says who found it")))):
            with self.subTest(name), mock.patch.dict(robot.RULES, smell=("hold", "bad_reading", "made up")):
                a, bus, said, seen = self.doubted("hold", .5, change)
                self.assertEqual(seen["why"], "bad_reading")
                self.orders(said, True)
                self.assertTrue(all(seen["really"]))                # although it stands where a hand could come
        a, bus, q0 = arm()
        a.connect(), a.enable()
        for rule, (does, *_) in robot.RULES.items():
            for stage in ("hold", "to start", "weigh", "lean back", "weigh again", "back", "go", "a new stage"):
                h, a.proved = run.Held(None, a, None, q0), np.full(6, a.limits.proven[1])
                h.stage, h.trusted, a.rule = stage, a.reading.q["a"], rule
                self.assertEqual(h.hand_may_come(), rule in ("thermometer", "same") and stage in ("hold", "to start", "weigh", "go"), (rule, stage))
        for before, now in ((q0 + run.LEAN, q0), (None, q0), (q0, q0 + run.LEAN), (q0, q0 + [1.5, 0., 0., 0., 0., 0.]), (q0, q0 * np.nan), (q0, q0)):         # where the hand was before the doubt, and is now
            h = run.Held(None, a, None, q0)
            h.trusted, a.rule = before, "thermometer"
            a.reading.q["a"] = now
            self.assertEqual(h.hand_may_come(), before is q0 and now is q0)
            a.reading.q["a"] = q0
            self.assertEqual(h.hand_may_come(), before is q0 and now is q0)         # once no, always no
        for k in range(6):
            h, a.proved = run.Held(None, a, None, q0), np.full(6, a.limits.proven[1])
            h.trusted, a.rule = q0, "thermometer"
            a.proved[k] -= .01                      # one encoder of six has not followed for long enough
            self.assertFalse(h.hand_may_come())
            a.proved[k] += 9.                       # the arm trembles on
            self.assertFalse(h.hand_may_come())
        for shy, may in ((None, True), (0, False), (5, False)):          # when the arm has checked itself every joint must tremble, else nobody would see an encoder that freezes while somebody walks there
            h, a.proved, a.gate, a.held_at = run.Held(None, a, None, q0), np.full(6, a.limits.proven[1]), np.zeros(6), a.clock()
            h.trusted, a.rule = q0, "thermometer"
            self.assertTrue(h.checking() and h.hand_may_come())           # too early to judge
            a.gate[:], a.held_at = 1., a.clock() - run.CHECK_S - .1
            if shy is not None:
                a.gate[shy] = .9
            self.assertEqual(h.hand_may_come(), may)
            a.gate[:] = float(not may)
            self.assertEqual(h.hand_may_come(), may)    # judged once: a hand that takes hold ends the trembling, and that must not call it back

    def test_no_enter_counts_before_every_encoder_has_followed(self):
        """An encoder that freezes as the torque comes on, after its joint was moved by hand: Enter never counts, pressed too early or not, the screen names the joint, and the torque goes LET_GO_S after it came on. (After the
        separate check's chk5e-enter01: before, the motion began in 157 of 178 such runs.) Of one joint alone arm/robot.py says it sooner: the second half is for what it does not find."""
        for servo, name, early, limits in ((1, "shoulder pan", (), {}), (6, "wrist roll", (1., 4.), {}), (1, "shoulder pan", (), self.LATE), (6, "wrist roll", (1., 4.), self.LATE), (None, "", (), {})):
            with self.subTest(name, limits=limits):
                a, bus, q0 = arm()
                a.limits, soon = dataclasses.replace(a.limits, **limits), bool(servo and not limits)
                bus.hand = "start"
                with Owner_s_hands(a, Enter_starts_the_motion_now=b"") as owner, stopkey(a) as keys:
                    a.connect()
                    h = run.Held(player.make(AT, a.spec, a.kin), a, keys, q0)
                    a.enable()
                    if servo:
                        bus.stick([servo])
                    r, todo, named, on = a.step(h.step(a.reading)), list(early), None, a.clock()
                    try:
                        while not h.counts:
                            if todo and a.clock() - on >= todo[0]:
                                todo.pop(0), owner.press(b"\n"), self.assertTrue(keys.enter.wait(5.))
                            r = a.step(h.step(r))
                            named = named or (a.clock() - on if any("Not yet" in x for x in owner.said) else None)
                    except api.Stopped as e:
                        self.assertEqual((e.reason, e.torque_cut, h.counts, h.stage, bus.on), ("overload", True, False, "hold", False))
                        if soon:
                            self.assertIn(f"servo {servo} reads the same place while its goal goes to and fro", e.detail)
                            self.assertLess(a.clock() - on, 3.5)
                        else:
                            self.assertIn(f"servo {servo} ({name}) did not follow the trembling in the first {run.LET_GO_S:.0f} seconds with torque", e.detail)
                            self.assertAlmostEqual(named, run.WARN_S, delta=.1)
                            self.assertIn(f"Not yet: servo {servo} ({name}) did not follow", " ".join(owner.said))
                        self.assertNotIn("Enter starts the motion now", " ".join(owner.said))
                    self.assertEqual((h.counts, named is None), (servo is None, servo is None or soon))
                    if not soon:
                        self.assertAlmostEqual(a.clock() - on, run.LET_GO_S, delta=.1)
                    a.stop("owner_key")

    def test_an_arm_that_stops_trembling_before_the_motion(self):
        """Enter counts, and then a joint pushes so hard that nothing trembles any more: a hand that leans on it, or a servo whose encoder froze. For less than a second that is nothing. After that the screen says so, Enter starts
        nothing, and after LEANS_S the torque goes. Before, the arm stood there until the key came, in one simulated run 137 mm beside its place."""
        a, bus, q0 = arm()
        bus.hand = "start"
        with Owner_s_hands(a, Enter_starts_the_motion_now=b"") as owner, stopkey(a) as keys:
            a.connect()
            h = run.Held(player.make(AT, a.spec, a.kin), a, keys, q0)
            a.enable()
            r, touch = a.step(h.step(a.reading)), a.touch.copy()
            while not h.counts:
                r = a.step(h.step(r))
            for lasts in (.8, 9.):
                t, a.touch, pressed, before = a.clock(), .01 * touch, False, len(owner.said)
                with contextlib.suppress(api.Stopped):
                    while a.clock() - t < lasts:
                        if a.clock() - t > 1.6 and not pressed:
                            pressed = not owner.press(b"\n") and self.assertTrue(keys.enter.wait(5.)) is None
                        r = a.step(h.step(r))
                a.touch = touch
                if lasts < 1.:
                    while a.clock() - t < 5.:
                        r = a.step(h.step(r))
                    self.assertEqual((len(owner.said), h.quiet, h.stage), (before, 0., "hold"))
            self.assertAlmostEqual(a.stopped_at - t, run.LEANS_S, delta=.7)
        self.assertEqual((a.rule, a.why[0], h.stage, bus.on), ("frozen", "overload", "hold", False))
        self.assertRegex(a.why[1], r"^for 3 seconds nothing could tremble, because servo \d \([a-z ]+\) pushed with load [+-]0\.\d\d: something leans on the arm, or an encoder stands still$")
        self.assertIn("The arm cannot tremble any more, because servo", " ".join(owner.said))
        self.assertIn("Not now: the arm does not tremble", " ".join(owner.said))

    def test_a_second_doubt_calls_the_hand_back(self):
        """The thermometer dies and a hand is asked for. Then a servo is far behind its goal: from now on nobody knows where the arm is."""
        def change(a, b):
            b.cold, wait = {3}, a.wait_for_hand

            def later(*x):
                cycle, n = a._cycle, []
                a._cycle = lambda c: (n.append(1), len(n) == 100 and watch.CAUSES["lying"](b, a), cycle(c))
                wait(*x)
            a.wait_for_hand = later
        a, bus, said, seen = self.doubted("hold", 2.5, change)
        first, _, then = said.partition("\a*** STAY AWAY NOW, ITS POSE IS NOT CERTAIN ANY MORE: servo ")
        self.assertIn("Go to it now", first)
        self.assertNotIn("STAY AWAY", first)
        for there in ("far behind its goal", "hands off and step back", "From YOUR PLACE press any key: it falls, perhaps BACKWARDS", "STAY AWAY and press any key. 10 seconds left, then it lets go by itself"):
            self.assertIn(there, then)
        for gone in ("Go to it now", "waiting for your hand", "Take hold"):
            self.assertNotIn(gone, then)

    def test_nobody_goes_to_an_arm_whose_torque_may_still_be_on(self):
        """The servo bus dies in the middle of a try. What the program asks next (did it lift the object, does it rest at its goal) sends the owner to the table, so the power has to be off first."""
        a, bus, q0 = arm()
        bus.hand = "start"
        asked, watch_ = [], bus.watch

        def watching():
            watch_()
            if a.reading is not None and a.reading.t > 3. and not asked[1:]:
                bus.inject_fault("buserror")
        bus.watch = watching
        with tempfile.TemporaryDirectory() as tmp, Owner_s_hands(a) as owner, contextlib.redirect_stdout(io.StringIO()):
            why, _, _ = run.watched(a, player.make(AT, a.spec, a.kin), q0, tmp, "p-block-00", ask=lambda s: asked.append(s) or ("no phone" if "film" in s else ""), controller="arm.player", test=TEST, sheet=trial.nominal_sheet())
        self.assertEqual((why, a.why[2]), ("bus_error", False))
        self.assertIn(robot.CUT_POWER, owner.said[-1])
        self.assertEqual(len(asked), 2)
        self.assertIn("Do not go near the arm yet. Switch its power off, from YOUR PLACE", asked[-1])
        bus.clear_faults()

    def test_the_end_of_a_motion_that_is_not_in_front(self):
        """No plan ends there. If one ever does, the arm is not to be taken by hand"""
        a, bus, q0 = ready()
        for q, away in ((q0, False), (q0 + run.LEAN, True)):
            a.tell, a.step = (said := []).append, mock.Mock(side_effect=api.Stopped("owner_key"))
            a.reading.q["a"], a.asked = q, q
            run.hold(a)
            self.assertEqual(("STAY AWAY. From YOUR PLACE press any key" in said[0], "Take hold of the arm, from its RIGHT side only" in said[0]), (away, not away))

    def test_the_words_of_the_robot_that_are_replaced(self):
        """arm/robot.py says them in one piece. If they change there, this fails before an owner reads two orders that disagree."""
        a, bus, q0 = arm()
        said = []
        a.tell, a.comes = said.append, 0.
        a.connect(), a.enable()
        with self.assertRaises(api.Stopped):
            a.wait_for_hand("same", "a test")
        self.assertTrue(said[0].startswith(run.HOLDS + "a test.\n    It keeps its torque. Take hold of it from the side"), said[0])
        self.assertEqual(run.in_words("Torque is on", None), "Torque is on")

    def test_there_only_where_the_torque_comes_on(self):
        """A joint may be within the 0.25 rad of the start pose and still outside the limits that enable() checks: the wrist's end is 0.15 rad above it. (13 of 64 rough poses of the separate check.) The screen then
        says which joint has to go which way."""
        for k in range(6):
            for way in (1., -1.):
                a, bus, q0 = arm()
                bus.hand = True
                if k == 3 and way > 0.:
                    bus.d.qpos[bus.qa[3]] = a.span[1][3] + .03              # its real end
                else:
                    a.span = a.span + np.outer([way < 0., way > 0.], np.eye(6)[k]) * (q0[k] + .1 * way - a.span[int(way > 0.)][k])        # an arm whose servo's scale ends there
                    bus.d.qpos[bus.qa[k]] = q0[k] + .12 * way
                a.connect()
                with Owner_s_hands(a, THERE=b"") as owner, stopkey(a) as keys:
                    wait, n = a.sleep, []

                    def sleep(s):
                        n.append(1)
                        self.assertLess(len(n), 30, owner.said)            # else it would ask for ever
                        if len(n) == 3:
                            owner.press(b"\n"), time.sleep(.12)            # too early
                        if len(n) == 6:
                            self.assertNotIn("THERE", " ".join(owner.said))
                            bus.d.qpos[bus.qa[k]] = q0[k] + .02 * way       # done as told
                            bus.d.qpos[bus.qa[:6]] += .02 * (np.arange(6) != k)        # and the other joints go along a little
                            bus.power(False)
                        if len(n) == 8:
                            owner.press(b"\n"), time.sleep(.12)
                        wait(s)
                    a.sleep = sleep
                    owner.unlifted(a, q0, keys, owner.tell)
                a.sleep = wait
                self.assertRegex(owner.said[0], rf"^  {re.escape(WAYS[a.spec.arms['a'][k].name][int(way > 0.)])} by (5|10) degrees \(that joint is at the end of its range, and there it gets no torque\)$")
                self.assertIn("THERE", owner.said[-1])
                a.enable()                                                  # and there the torque does come on
                a.stop("owner_key")

    def test_a_roughly_right_start_pose_is_enough(self):
        """Nobody holds six joints to a degree with one hand. The powered arm goes the rest of the way slowly."""
        a, bus, q0 = arm()
        bus.hand = True
        rng = np.random.default_rng(3)
        bus.d.qpos[bus.qa[:6]] += rng.choice([-.2, .2], 6)
        c = player.make(AT, a.spec, a.kin)
        with tempfile.TemporaryDirectory() as tmp, Owner_s_hands(a) as owner, contextlib.redirect_stdout(io.StringIO()):
            why, told, went = run.watched(a, c, q0, tmp, "p-block-00", ask=lambda s: "no phone" if "film" in s else "", controller="arm.player", test=TEST, sheet=trial.nominal_sheet())
            rows = record.read_stream(Path(tmp) / "p-block-00.jsonl")
        self.assertEqual((why, went, c.outcome), ("done", True, "finished"), owner.said)
        t = [r["t"] for r in rows if r["kind"] == "mark" and r["name"] in ("to start", "weigh")]
        self.assertGreater(t[1] - t[0], 1.5)

    def test_a_limp_arm_that_nobody_holds_never_gets_torque(self):
        """The model falls when it is let go. The screen then asks for the start pose, for as long as it takes, and Enter alone does nothing."""
        a, bus, q0 = arm()
        bus.hand = False
        a.connect()
        a.sleep(1.)
        self.assertGreater(float(np.abs(a.look().q["a"] - q0).max()), .3)
        with Owner_s_hands(a) as owner, stopkey(a) as keys:
            wait, n = a.sleep, []

            def sleep(s):
                n.append(1)
                if len(n) == 5:
                    owner.press(b"\n")
                if len(n) == 10:
                    owner.press(b"q")
                time.sleep(.06)
                wait(s)
            a.sleep = sleep
            with self.assertRaises(api.Stopped):
                run.guide(a, q0, keys, owner.tell)
        self.assertNotIn("THERE", " ".join(owner.said))
        self.assertIn("raise the", " ".join(owner.said))
        self.assertGreaterEqual(len(n), 9)
        self.assertFalse(any(e["event"] == "torque" and e["on"] for e in getattr(bus, "events", ())))

    def test_a_whole_rehearsal_and_ctrl_c_in_a_real_terminal(self):
        """``python -m arm.run rehearse`` as the owner types it: its own process, the bridge in another, a pseudo-terminal in front."""
        tmp, mine = tempfile.TemporaryDirectory(), HERE.parent / "private" / "rehearsal"
        self.addCleanup(tmp.cleanup)
        before = sorted(mine.rglob("*")) if mine.exists() else None
        pid, fd = pty.fork()
        if not pid:
            os.chdir(HERE.parent)
            os.execv(sys.executable, [sys.executable, "-m", "arm.run", "rehearse", "--object", "block", "--out", tmp.name])
        said, done, end = b"", 0, time.monotonic() + 120.
        answers = [(b"one hand at the power switch. Enter", b"\n"), (b"why there is no film", b"none\n"), (b"THERE. Go on holding", b"\n"), (b"Enter starts the motion", b"\n")]
        try:
            while time.monotonic() < end:
                if select.select([fd], [], [], .1)[0]:
                    try:
                        said += os.read(fd, 4096)
                    except OSError:
                        break
                if answers and answers[0][0] in said:
                    time.sleep(.3)
                    os.write(fd, answers.pop(0)[1])
                    done = time.monotonic()
                elif not answers and time.monotonic() - done > 22. and done:     # the arm weighs itself for about 15 s, then the motion begins
                    os.write(fd, b"\x03")
                    done = 0
                if b"Stopped: owner_key" in said and b"y/n" in said:
                    os.write(fd, b"n\n")
                    said = said.replace(b"y/n", b"")
        finally:
            with contextlib.suppress(ProcessLookupError):
                os.kill(pid, signal.SIGKILL)
            os.waitpid(pid, 0)
            os.close(fd)
        text = said.decode(errors="replace")
        self.assertIn("Stopped: owner_key, stop key. Torque off is confirmed.", text)
        self.assertIn('"stop": "owner_key"', text)              # it had begun, so the questions came and the try counts
        self.assertNotIn("The motion is over", text)
        self.assertNotIn("Traceback", text)
        self.assertEqual([p.name for p in Path(tmp.name).glob("*.jsonl")], ["rehearsal-block-00.jsonl"])
        self.assertEqual(sorted(mine.rglob("*")) if mine.exists() else None, before)       # a test takes none of the owner's names

    def test_names_never_run_out(self):
        """After 26 rehearsals of one object python -m arm.run rehearse ended in a traceback"""
        with tempfile.TemporaryDirectory() as tmp:
            got = []
            for _ in range(26 + 26 ** 2 + 30):
                got.append(run.free_id(tmp, "rehearsal-block-00"))
                (Path(tmp) / f"{got[-1]}.jsonl").touch(exist_ok=False)
            self.assertEqual(len(set(got)), len(got))
            self.assertEqual([x.removeprefix("rehearsal-block-00") for x in (*got[:3], got[25], got[26], got[27], got[52], got[701], got[702])], ["", "b", "c", "z", "aa", "ab", "ba", "zz", "aaa"])
            self.assertEqual(run.free_id(tmp, "rehearsal-block-0"), "rehearsal-block-0")    # another name's logs don't count
            (Path(tmp) / f"{got[5]}.jsonl").unlink()
            self.assertEqual(run.free_id(tmp, "rehearsal-block-00"), got[5])

    def test_rehearsals_go_on_after_26(self):
        """The whole command, with the names of 27 rehearsals gone and the arm's own part left out. A rehearsal is never written where the real tries are."""
        r = dict(metrics=dict(again=True))
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(run, "owner_try", return_value=r) as tried, contextlib.redirect_stdout(io.StringIO()):
            for s in ("", *"bcdefghijklmnopqrstuvwxyz", "aa"):
                (Path(tmp) / f"rehearsal-block-00{s}.jsonl").touch()
            with mock.patch("sys.argv", ["", "rehearse", "--out", tmp]):
                run.main()
            self.assertIn("rehearsal-block-00ab", [x for x in tried.call_args.args if isinstance(x, str)])
            for there in (run.OUT, run.OUT / "x"):
                with mock.patch("sys.argv", ["", "rehearse", "--out", str(there)]), self.assertRaisesRegex(SystemExit, "Rehearsals never go where the real tries are"):
                    run.main()
            self.assertEqual(tried.call_count, 1)

    def test_a_log_that_is_set_aside_never_takes_the_place_of_another(self):
        """Not even when two get the same name in the same microsecond, and if the folder can't take it, the log stays where it is and the next run gets another id"""
        with tempfile.TemporaryDirectory() as tmp:
            tmp, clock = Path(tmp), mock.Mock()
            clock.datetime.now.side_effect = [datetime.datetime(2027, 1, 2, 10, 0, 0, n) for n in (5, 5, 5, 6)]
            with mock.patch.object(run, "datetime", clock):
                for text in ("first", "second"):
                    (tmp / "x.jsonl").write_text(text)
                    run.set_aside(tmp / "x.jsonl")
                    self.assertFalse((tmp / "x.jsonl").exists())
            self.assertEqual({p.name: p.read_text() for p in (tmp / "not-started").iterdir()}, {"x-20270102100000000005.jsonl": "first", "x-20270102100000000006.jsonl": "second"})
            (tmp / "x.jsonl").write_text("third")
            with mock.patch.object(run, "datetime", mock.Mock(datetime=mock.Mock(now=lambda: datetime.datetime(2027, 1, 2, 10, 0, 0, 5)))):
                self.assertEqual(run.set_aside(tmp / "x.jsonl"), tmp / "x.jsonl")
            self.assertEqual((tmp / "x.jsonl").read_text(), "third")
            self.assertEqual(run.free_id(tmp, "x"), "xb")

    def test_a_disk_that_takes_no_link_loses_no_log(self):
        with mock.patch("os.link", side_effect=OSError(errno.EPERM, "no links here")):
            r = self.run_with(keys={"Torque_is_on": b"q"})
        self.assertEqual((r.why, r.went, r.files), ("owner_key", False, ["p-block-00.jsonl"]))

    def test_nobody_held_the_arm_and_it_did_not_follow(self):
        """The screen then says what to do: no series of further starts, power off, and the agent gets the log. Not after another stop, where that would be wrong."""
        for servo, there in ((5, True), (None, False)):
            with self.subTest(servo):
                r = self.run_with(hand="start", as_the_torque_comes=lambda b: b.stick([servo]) if servo else None, keys={} if servo else {"Torque_is_on": b"q"})
                text = "\n".join(r.said) + r.out
                self.assertEqual(run.NOBODY in text, there)
                if there:
                    self.assertIn("reads the same place while its goal goes to and fro", r.arm.why[1])
                    self.assertIn("Did somebody still hold or touch the arm when it let go? Tell the agent yes or no. If nobody did, do not start it again to see whether it happens again", text)
                    self.assertIn("The lead engineer reads that before any second start", text)
                    self.assertFalse(run.again(r.arm, r.why))
                    self.assertIn("arm.run why", text)
        self.assertIn("Switch the arm's power off, pull its USB cable, and show the agent the sentence above", run.SHOW)


class Why(unittest.TestCase):
    """python -m arm.run why, which an agent runs after a stop"""

    @classmethod
    def setUpClass(cls):
        """Seven stops with a known cause, on simulated arms, and one that is put together from the last of them but two"""
        cls.tmp = tempfile.TemporaryDirectory()
        cls.logs = {}
        for a, name in ((8, "held as the torque comes on"), (9, "held or pushed after the motion"), (7, "encoder freezes as the torque comes on"), (7, "loads 0.4 of what they were"), (9, "loads 2.5 times what they were"),
                        (7, "cable, servos k to 7 silent"), (9, "horn slips in the motion")):
            x, rows = firm.happened(a, name)
            path = Path(cls.tmp.name) / "cal1" / f"{len(cls.logs)}.jsonl"
            path.parent.mkdir(exist_ok=True)
            path.write_text("".join(json.dumps(dict(r, started_at=f"2027-01-02T10:0{len(cls.logs)}") if r["kind"] == "header" else r) + "\n" for r in rows))
            cls.logs[name] = path
        rows = record.read_stream(cls.logs["loads 2.5 times what they were"])                # the screen's other sentence, which none of 28 arms with published servos got to: the load limit came first
        rows[-1].update(rule="frozen", stage="hold", sentence="overload: in the first 6 seconds with torque nothing could tremble, because servo 4 (wrist flex) pushed with load +0.41 all the time: something leans on the arm, or its load readings are too large")
        cls.logs["loads too large, so nothing trembles"] = path = Path(cls.tmp.name) / "cal1" / "a.jsonl"
        path.write_text("".join(json.dumps(dict(r, started_at="2027-01-02T09:00") if r["kind"] == "header" else r) + "\n" for r in rows))

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_it_names_the_cause_and_says_when_it_cannot(self):
        """Behind each of these a slipped horn or stripped gears can hide, or the next start would end the same way: no start before the check by hand, whatever fits best"""
        for name, fits, there in (
                ("held as the torque comes on", ["held"], ("so the push was real", "both hands off the arm", "servo 2 at load")),
                ("held or pushed after the motion", ["held"], ("stage: after the motion", "4 wrist flex")),
                ("encoder freezes as the torque comes on", ["held", "encoder"], ("THE LOG CANNOT TELL these apart: an arm that was held or pushed and an encoder that stands still", "servo 5 reads the same place while its goal goes to and fro",
                                                                                "If nobody held it: no series of further starts", "ASKED AND MOVED")),
                ("loads 0.4 of what they were", ["scale"], ("(servo 2)", "one common scale, nothing broken", "the lead's decision")),
                ("loads 2.5 times what they were", ["scale"], ("the loads are 2.", "RULE    load (cuts the torque at once)")),
                # A healthy arm whose loads read too large: nothing trembles then, so no joint can follow. The screen must not blame six joints for that
                ("loads too large, so nothing trembles", ["scale"], ("in the first 6 seconds with torque nothing could tremble, because servo 4 (wrist flex) pushed with load", "took the arm's own weight for a push")),
                ("cable, servos k to 7 silent", ["cable"], ("from servo 6 to the end of the chain, so look first at the cable between servos 5 and 6", "Each plug")),
                ("horn slips in the motion", ["horn"], ("jumped by", "in a NEW folder"))):
            with self.subTest(name):
                got, text = why.judge(record.read_stream(self.logs[name])), why.report(self.logs[name])
                self.assertEqual(got["fits"], fits)
                self.assertIn("ANOTHER START? NO: ", text)
                for x in ("a MOCK arm, simulated. Nothing here is about the real one", "THE LAST 2 SECONDS", "LIKELY CAUSES, the harmless ones first", "arm power off and USB out", *there):
                    self.assertIn(x.lower(), text.lower())
                order = [text.index(CAUSE[0]) for CAUSE in why.CAUSES.values()]
                self.assertEqual(order, sorted(order))                      # always from the most to the least harmless
                self.assertEqual(len(re.findall(r"^  [1-7] ", text, flags=re.M)), 7 + 6 * bool(got["shaken"]))
                self.assertTrue(got["shaken"] or "ASKED AND MOVED" not in text)
                if got["rule"] in why.HIDES:
                    self.assertTrue({"slide", "gears"} <= {*got["possible"], *got["fits"]}, got["possible"])
                    self.assertIn(f"  - {why.BY_HAND}", text)
                    self.assertIn(why.FIRST, got["start"][1])

    def test_the_check_by_hand_finds_a_stripped_joint(self):
        """A joint without teeth turns freely, so "goes freely" must not be what the owner looks for"""
        texts = [why.BY_HAND, why.FIRST, *(x for c in (*why.CAUSES.values(), *why.OTHERS.values()) for x in c)]
        self.assertNotRegex(" ".join(texts).lower(), "goes freely|turns freely|moves freely|runs freely")
        for there in ("it must resist turning as they do", "its horn screw must be tight", "more easily than its neighbours"):
            self.assertIn(there, why.BY_HAND)
        for k in ("held", "encoder", "gears"):
            self.assertIn(why.BY_HAND, why.CAUSES[k][1])
        self.assertIn("resists turning like its neighbours, and its horn screw is tight", why.FIRST)

    def test_only_a_harmless_stop_keeps_its_yes(self):
        """Every rule, at every stage, whatever the screen had said: yes after the owner's own key and after a laptop that was late, and not even then if a joint was limp, had jumped or stood still"""
        head = record.read_stream(self.logs["held as the torque comes on"])[0]
        for rule, (_, reason, _) in robot.RULES.items():
            for stage in ("hold", "to start", "weigh", "go"):
                for again in (True, False):
                    got = why.judge([head, dict(kind="end", t=1., stop=reason, sentence=f"{reason}: servo 3", rule=rule, stage=stage, again=again)])
                    self.assertEqual(got["start"][0], "yes" if rule == "late" or rule == "key" and again else "unknown" if rule == "key" else "no", (rule, stage, again))
                    if rule in why.HIDES:
                        self.assertTrue(got["start"][1].startswith("first the check by hand with the power off"), got["start"])
        self.assertEqual(set(why.HIDES), {"follow", "lying", "limits", "stuck", "frozen", "load"})
        for rule, again in (("key", True), ("late", False), (None, True)):
            for what in ("limp", "jumped", "stood"):
                out = dict(rule=rule, fits=[], again=again, finished=True, servos=[], limp=[], jumped=[], stood=[])
                self.assertEqual(why.start(out, False)[0], "yes")
                verdict, text = why.start(dict(out, **{what: [2]}), False)
                self.assertEqual(verdict, "no")
                self.assertIn(why.FIRST, text)

    def test_a_joint_that_is_limp(self):
        """Its gears turn empty in the motion: far behind its goal with hardly any load. The owner's key ended it, and there is no yes all the same"""
        rows = record.read_stream(self.logs["held or pushed after the motion"])
        maps, at = rows[0]["robot"]["mapping"], [n for n, r in enumerate(rows) if r["kind"] == "read" and r["fresh"] and r["raw"]]
        n0 = next(n for n in at if rows[n]["t"] > rows[at[-1]]["t"] - 3.)
        cut = [r for r in rows[:at[-1]] if r["kind"] != "event" or r["name"] != run.AFTER]
        rest = next(r for r in reversed(rows[:n0]) if r["kind"] == "cmd" and r["raw"])
        for n, r in enumerate(cut[n0:], n0):
            if r["kind"] == "cmd":
                cut[n] = dict(rest, t=r["t"])
            elif r["kind"] == "read" and r["raw"]:
                load = list(r["load"][robot.TAG])
                load[2] = .01
                cut[n] = dict(r, raw=[rest["raw"][k] + (150 if k == 2 else 0) for k in range(7)], load={robot.TAG: load})
        got = why.judge([*cut, dict(kind="end", t=cut[-1]["t"], stop="owner_key", rule="key", again=True, stage="go", sentence="owner_key: stop key")])
        self.assertEqual((got["limp"], got["start"][0]), ([3], "no"))
        self.assertRegex(got["start"][1], "servo 3 was far behind its goal with hardly any load.*: first the check by hand")
        got = why.judge([*cut, dict(kind="end", t=cut[-1]["t"], stop="overload", rule="follow", again=False, stage="go", sentence="overload: servo 3 stays 0.23 rad behind its goal")])
        self.assertIn("gears", got["fits"])
        self.assertIn("slide", got["possible"])
        self.assertEqual(got["start"][0], "no")

    def test_a_joint_that_moves_too_little_is_no_stuck_encoder(self):
        """If a joint moves by less than counts as following, its number still changes, and the agent is told that; one that stood still to the last tick may be stuck. An encoder that followed and then stopped in the motion is
        never taken for a hand. Neither is a reason for another start before the check by hand."""
        rows = record.read_stream(self.logs["encoder freezes as the torque comes on"])
        self.assertEqual(why.judge(rows)["fits"], ["held", "encoder"])
        n = 0
        for r in rows:
            if r["kind"] == "read" and r["raw"]:
                n += 1
                r["raw"][4] += n // 8 % 3                   # two ticks to and fro, 0.2 degrees
        got = why.judge(rows)
        self.assertEqual((got["fits"], got["possible"], got["start"][0]), (["held"], ["encoder", "slide", "gears"], "no"))
        self.assertIn("servo 5 did move a little in the last second, by 0.2 degrees: its encoder is alive", got["because"]["held"][0])
        self.assertIn("If nobody held it: no series of further starts", got["because"]["held"][1])
        x, rows = firm.happened(8, "encoder freezes in the motion")
        got = why.judge(rows)
        self.assertEqual((got["fits"], got["start"][0]), (["encoder"], "no"))

    def test_nothing_trembled_because_an_encoder_stood_still(self):
        rows = record.read_stream(self.logs["encoder freezes as the torque comes on"])
        rows[-1] = dict(rows[-1], sentence="overload: for 3 seconds nothing could tremble, because servo 5 (wrist yaw) pushed with load +0.23: something leans on the arm, or an encoder stands still")
        got = why.judge(rows)
        self.assertEqual((got["rule"], got["fits"], got["start"][0]), ("frozen", ["held", "encoder"], "no"))
        self.assertIn("servo 5 read the same place to the last digits all the while", got["because"]["encoder"][0])
        rows[-1]["sentence"] = rows[-1]["sentence"].replace("servo 5 (wrist yaw)", "servo 3 (elbow flex)")
        self.assertEqual(why.judge(rows)["fits"], ["held"])
        rows[-1]["sentence"] = "overload: servo 5 has read the same place for 4.0 s and reports load +0.23: held fast, or its encoder is stuck"
        for stage, fits in (("hold", ["held", "encoder"]), ("weigh again", ["encoder"])):
            rows[-1]["stage"] = stage
            got = why.judge(rows)
            self.assertEqual((got["rule"], got["fits"], got["start"][0]), ("frozen", fits, "no"))
            self.assertIn("servo 5 read the same place for longer than a healthy joint does", got["because"]["encoder"][0])
            self.assertNotIn("the others followed", str(got["because"]))
        rows[-1]["sentence"] = "overload: the number of servo 5 runs away from its goal, 0.020 rad in 0.5 s, although it pushes the other way with load +0.23: its encoder is broken, or somebody pushes the arm"      # robot.Limits.away
        for stage, fits in (("hold", ["held", "encoder"]), ("weigh again", ["encoder"])):
            rows[-1]["stage"] = stage
            got = why.judge(rows)
            self.assertEqual((got["rule"], got["servos"], got["fits"], got["start"][0]), ("frozen", [5], fits, "no"))
            self.assertIn("the number of servo 5 went one way while its motor pushed the other way", got["because"]["encoder"][0])

    def test_asked_and_moved(self):
        """After "did not follow the trembling" the agent reads for each joint how far it was asked to go and how far it went, and so tells a stiff arm from a broken joint"""
        def table(path):
            text = why.report(path)
            lines = [re.split(r"\s{2,}", x.strip()) for x in text[text.index("ASKED AND MOVED"):].splitlines()[3:9]]
            self.assertEqual([x[0] for x in lines], [f"{i} {n}" for i, n in enumerate(("shoulder pan", "shoulder lift", "elbow flex", "wrist flex", "wrist yaw", "wrist roll"), 1)])
            return text, np.array([[float(v) for v in x[1:7]] for x in lines])
        text, got = table(self.logs["encoder freezes as the torque comes on"])
        self.assertEqual(got[4, 2:4].tolist(), [0., 0.])                    # broken: it stands still, however much is asked
        self.assertTrue((np.delete(got[:, 3], 4) > np.degrees(robot.SWUNG)).all(), got)
        self.assertGreater(got[4, 1], 2.5)                                  # and the program did ask for more than twice the first 0.7 degrees to either side
        self.assertRegex(text, r"5 wrist yaw .*<- named")
        # an arm four times as stiff as the bench's servo, with the P value of its kit's software: every joint moves a little, and more when more is asked
        x, rows = firm.attempt(7, gears=dict(gain=16., friction_scale=4., big_Nm=14., gear_load=.15, gear_mrad=10., dead_ticks=1.))
        self.assertEqual((x["rule"], x["stage"], x["began"], x["again"]), ("frozen", "hold", False, False))
        path = Path(self.tmp.name) / "stiff.jsonl"
        path.write_text("".join(json.dumps(r) + "\n" for r in rows))
        text, got = table(path)
        path.unlink()
        self.assertEqual(got[:, 5].tolist(), [16.] * 6)
        self.assertTrue((got[:, 1] > got[:, 0] + 1.).all(), got)
        self.assertGreater((got[:, 3] > 0.).sum(), 3, got)
        self.assertIn("ANOTHER START? NO: first the check by hand", text)
        # the sentence names one joint, the program believed it alone, and the owner may read that the others are well. They were not
        x = why.judge(rows)
        self.assertNotRegex(text, "the others followed|whatever the others did")
        self.assertEqual(x["fits"][0], "held", x["because"])
        self.assertNotIn("encoder", x["fits"])
        rows[-1]["sentence"] = "overload: servo 5 has read the same place for 4.0 s and reports load +0.23: held fast, or its encoder is stuck"
        x = why.judge(rows)
        self.assertEqual((x["fits"], x["start"][0]), (["held", "encoder"], "no"))
        self.assertRegex(x["because"]["encoder"][0], r"^servo 5 read the same place for longer than a healthy joint does\. Servos [\d, and]+ followed, but not far, servos? [\d, and]+ hardly moved either, by 0\.\d degrees at most$")
        self.assertRegex(x["because"]["held"][-2], r"None of the others went further than \d+% of the way that they were asked: an arm that is stiff all over looks like that")
        where = next(r["raw"] for r in rows if r["kind"] == "read" and r["raw"])
        for r in rows:                                              # and if hardly any of them moved, no single encoder is to blame
            if r["kind"] == "read" and r["raw"]:
                r["raw"] = where
        x = why.judge(rows)
        self.assertEqual((x["fits"], x["start"][0]), (["held"], "no"))
        self.assertRegex(x["because"]["encoder"][0], r"But servos 1, 2, 3, 4 and 6 hardly moved either, by 0\.0 degrees at most\. One encoder that fails does not hold the others back")
        self.assertIn("Servos 1, 2, 3, 4, 5 and 6 stood still or nearly so, all at once: an arm that is held, or stiff all over, looks like that", str(x["because"]["held"]))
        # three times the friction: the start works, and later the program believes one joint alone
        x, rows = firm.attempt(8, gears=dict(gain=16., friction_scale=3., big_Nm=14., gear_load=.15, gear_mrad=10., dead_ticks=1.))
        self.assertRegex(rows[-1]["sentence"], r"servo \d reads the same place while its goal goes to and fro")
        x = why.judge(rows)
        self.assertEqual((x["fits"][0], x["start"][0]), ("held", "no"))
        self.assertRegex(str(x["because"]["held"]), r"None of the others went further than \d+% of the way")
        for a in (7, 8, 9):                                         # and an encoder that does freeze is never called alive, nor its arm stiff
            x = why.judge(firm.happened(a, "encoder freezes in the motion")[1])
            self.assertIn("encoder", x["fits"], a)
            self.assertNotRegex(str(x["because"]), "stiff all over|is alive")

    def test_one_joint_that_is_named_and_what_the_others_did(self):
        """It says only what the log shows: who followed, that last digits jumped, or that there is nothing to read"""
        rows = record.read_stream(self.logs["encoder freezes as the torque comes on"])
        got = why.judge(rows)
        self.assertRegex(got["because"]["encoder"][0], r"^servo 5 stood still for the last \d\.\d s while its goal moved\. Servos 1, 2, 3, 4 and 6 followed$")
        r = np.random.default_rng(1)
        jumping = [dict(x, raw=[*x["raw"][:4], x["raw"][4] + int(r.integers(-3, 4)), *x["raw"][5:]]) if x["kind"] == "read" and x["raw"] else x for x in rows]
        got = why.judge(jumping)
        self.assertRegex(got["because"]["encoder"][0], "^the last digits of servo 5 went on jumping, but not as its goal went: an encoder that froze does that. Servos 1, 2, 3, 4 and 6 followed$")
        self.assertEqual(got["fits"], ["held", "encoder"])
        got = why.judge([x for x in rows if x["kind"] in ("header", "end")])
        self.assertEqual((got["joints"], got["start"][0]), ([], "no"))
        self.assertIn("The log holds no readings, so it does not say whether the others followed", got["because"]["encoder"][0])
        self.assertNotIn("stood still together", str(got["because"]))

    def test_it_only_reads(self):
        """No socket, no bridge, no port, no program, no file written, and nobody is asked for the owner's flag. Also with a log that says it is of the real arm."""
        path = Path(self.tmp.name) / "real.jsonl"
        rows = record.read_stream(self.logs["held as the torque comes on"])
        path.write_text("".join(json.dumps(dict(r, source="real") if r["kind"] == "header" else r) + "\n" for r in rows))
        no, opened, real_open = mock.Mock(side_effect=AssertionError("it only reads")), [], io.open

        def reading(name, mode="r", *a, **k):
            opened.append(mode)
            return real_open(name, mode, *a, **k)
        with mock.patch("socket.socket", no), mock.patch("subprocess.Popen", no), mock.patch.object(link, "Link", no), mock.patch.object(run, "owner_arm", no), mock.patch.object(setup, "guard", no), mock.patch.object(setup, "owner_config", no), \
                mock.patch("builtins.open", reading), mock.patch("os.open", no), mock.patch("sys.argv", ["", "why", str(path)]), contextlib.redirect_stdout(io.StringIO()) as out:
            run.main()
        self.assertTrue(opened and set(opened) <= {"r", "rb"}, opened)
        self.assertIn("the REAL arm", out.getvalue())
        self.assertIn("No agent starts the arm", out.getvalue())
        self.assertNotIn("--owner", out.getvalue())
        path.unlink()

    def test_which_log(self):
        """The one that is named, by its path, its folder or its id; else the newest under private. One without an end says so, and a mock arm never hides that it is one."""
        folder = Path(self.tmp.name) / "cal1"
        self.assertEqual(why.find(folder)[0], self.logs["horn slips in the motion"])
        with mock.patch.object(why, "PRIVATE", Path(self.tmp.name)):
            self.assertEqual(why.find()[0], self.logs["horn slips in the motion"])
            self.assertIn("None of them is of the real arm", why.find()[1])
            self.assertEqual(why.find("3")[0], folder / "3.jsonl")
            with self.assertRaisesRegex(SystemExit, "No log of a motion at p1-block-00"):
                why.find("p1-block-00")
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(why, "PRIVATE", Path(tmp)):
            with self.assertRaisesRegex(SystemExit, "Name one"):
                why.find()
            half = Path(tmp) / "half.jsonl"
            half.write_text(self.logs["horn slips in the motion"].read_text()[:200000] + '\n{"kind": "read", "t"')
            text = why.report(half)
            self.assertIn("the log has no end", text)
            self.assertIn("ANOTHER START? UNKNOWN", text)
            empty = Path(tmp) / "head.jsonl"
            empty.write_text(half.read_text().splitlines()[0] + "\n")         # it broke off before the first reading
            self.assertIn("nobody knows how", why.report(empty))

    def sentences(self):
        """(rule or None, reason or None, sentence) of every stop that arm/robot.py and arm/run.py can say, taken from their source, with made-up numbers in it"""
        def texts(node, fill):
            if isinstance(node, ast.Constant):
                return [str(node.value)]
            if isinstance(node, ast.Name) and node.id == "STIFF":
                return [run.STIFF]
            if isinstance(node, ast.JoinedStr):
                out = [""]
                for part in node.values:
                    out = [a + b for a in out for b in (texts(part.value, fill) if isinstance(part, ast.FormattedValue) else [part.value])]
                return out
            if isinstance(node, ast.BinOp):
                return [a + b for a in texts(node.left, fill) for b in texts(node.right, fill)]
            if isinstance(node, ast.IfExp):
                return texts(node.body, fill) + texts(node.orelse, fill)
            return [fill]
        out = []
        for name in ("robot.py", "run.py"):
            for node in ast.walk(ast.parse((HERE / name).read_text())):
                if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Attribute) or node.func.attr not in ("trip", "_strike", "fail", "wait_for_hand") or len(node.args) < 2:
                    continue
                first = node.args[0].values[0] if isinstance(node.args[0], ast.JoinedStr) else node.args[0]
                if not isinstance(first, ast.Constant):
                    continue                        # it passes on what another call said
                word, does = first.value.split()[0], node.func.attr
                for fill in ("3", "+0.52", "[3, 4]", "arm.shoulder_pan_joint=2.1000 rad outside [-1.9000, 1.9000]"):
                    for text in texts(node.args[-1], fill):
                        out.append((None, word, text) if does == "fail" else (word, robot.RULES[word][1], text))
        return out

    def test_every_rule_against_every_sentence(self):
        """What the program says leads to the rule that said it, and to no other: with the reason in front and without, with what came on top behind it, and in a log from before the rule was stored. bad_reading stands before
        four rules and before the sentence of arm.run.guide, and "reading: " is how the rule limits begins: once every sentence after bad_reading was taken for that rule."""
        said = self.sentences()
        self.assertEqual({r for r, _, _ in said if r}, set(robot.RULES))    # every rule has been heard
        head, hits = record.read_stream(self.logs["held as the torque comes on"])[0], set()
        for rule, reason, text in said:
            # sentences without a rule: what their reason stands for; at power-on a joint outside its limits is that rule
            want = rule or ("unread" if "from the start on" in text else why.SAME.get(reason, {"owner_key": "key"}.get(reason)))
            for full in (text, f"{reason}: {text}", f"{reason}: {text}; torque off: bus_hang: no answer to estop within 0.25 s", f"{reason}: {text}, while the arm held still because servo 3 at load +0.52"):
                self.assertEqual(why.named_by(full, reason), want, (full, reason))
            self.assertEqual(why.judge([head, dict(kind="end", t=1., stop=reason, sentence=f"{reason}: {text}", stage="go")])["rule"], want, text)
            alone = [r for words, r in why.SAID if re.search(words, text)]
            self.assertLessEqual(set(alone), {want}, text)                  # no pattern of another rule fits, so the order of the list doesn't matter
            hits |= {words for words, r in why.SAID if re.search(words, text)}
        self.assertEqual({words for words, _ in why.SAID} - hits, set())    # and no pattern is left over from a sentence that nobody says any more
        source = (HERE / "bridge" / "server.py").read_text()
        for words, text, rule in (("overheat: servo", "overheat: servo 3 at 71C (sustained)", "temperature"), ("overload: servo", "overload: servo 3 load 0.95 (sustained)", "load"), ("command watchdog", "command watchdog: no targets for 500ms", "late"),
                                  ("low voltage: servo", "low voltage: servo 3 at 9.0 V (sustained)", "volts"), ("servo restart: ", "servo restart: servo 3 has no torque", "settings"), ("the computer slept for", "the computer slept for 12 s while the arm had torque", "late")):
            self.assertIn(words, source)
            reason = link.why_tripped(text)
            self.assertEqual(why.named_by(f"{reason}: bridge: {text}", reason), rule, text)

    def test_every_rule_and_every_stop_of_the_bridge_is_known(self):
        """None leaves the agent without an answer"""
        for rule in robot.RULES:
            for stage in ("hold", "weigh", "go"):
                rows = [dict(kind="header", source="mock", robot=dict(name="am-arm200-stock", mapping=[dict(servoId=i) for i in IDS])), dict(kind="end", t=1., stop=robot.RULES[rule][1], sentence=f"{robot.RULES[rule][1]}: servo 3", rule=rule, stage=stage)]
                got = why.judge(rows)
                self.assertTrue(rule == "key" or got["fits"] or got["possible"], rule)
                self.assertIn(got["start"][0], ("yes", "no", "unknown"))
        for reason in ("overtemp", "overload", "deadman", "disconnect", "low_voltage", "servo_restart", "bus_hang", "bus_error", "internal", "lost_messages", "joint_limit", "owner_key"):
            rows = [rows[0], dict(kind="end", t=1., stop=reason, sentence=f"{reason}: something new", stage="go")]
            self.assertTrue(why.judge(rows)["start"][1], reason)


@contextlib.contextmanager
def stopkey(a):
    from arm.stopkey import StopKey
    with StopKey(sys.stdin.fileno(), a.key) as k:
        yield k


if __name__ == "__main__":
    unittest.main()
