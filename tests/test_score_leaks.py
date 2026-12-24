"""No injected error, true room or hidden seed can reach a controller.

Every input is traced: the brief, the room or the frame, the program with its notes, settings and feedback hooks, the
robot spec, the kinematics and the readings. Four kinds of check: search what is handed over for hidden values, compare it with
another world, try every way out of the closed process, and list what the controller's own modules import.
"""
import array
import ast
import contextlib
import copy
import ctypes
from decimal import Decimal
from fractions import Fraction
import functools
import json
import os
from pathlib import Path
import pickle
import random
import struct
import subprocess
import sys
import threading
from types import FunctionType, ModuleType
import unittest
from unittest.mock import patch
import weakref

import numpy as np

import control
from rig import api, g7 as sim, play, record
from score import closed, conditions, controllers, inside, leaks, run, sets, tricks, verdict

ROOT = Path(__file__).resolve().parents[1]
SALT = "0123456789abcdef"
SEEDS = [3_111_111_111, 2_222_222_221, 4_000_000_007]
SCENES = str(ROOT / "score" / "scenes" / "dev150.json")


def planned(task, familiar=True):
    i = next(i for i, c in enumerate(sets.read(sets.DEV)["cases"]) if c["task"] == task and (c["cell"] in sets.FAMILIAR) == familiar)
    r = sets.request(sets.DEV, i)
    return r, controllers.known(controllers.brief(r, {}), copy.deepcopy(r["room"])).prog


def robot(r, prog, name="firstbuild", seed=SEEDS[0]):
    e = conditions.Errors(conditions.CONDITIONS[name], seed)
    world = e.world(r["room"])
    bot = sim.G7Robot(dict(prog.c, mode="A", seed=SEEDS[1]), prog, world=world, zero=e.zero, play=e.play, seed=SEEDS[2],
                      build=conditions.builder(e, r["room"], world))
    return bot, leaks.secrets(e, SEEDS, SALT, r["room"], world, request=r), world


def drive(bot, player, seconds, start=0.):
    """Readings and commands of the first seconds. Integrates physics, so keep it short."""
    seen, sent = [bot.connect()], []
    bot.enable()
    while bot.i * bot.dt < seconds:
        sent.append(player.step(copy.deepcopy(seen[-1])))
        seen.append(bot.step(copy.deepcopy(sent[-1])))
    return seen, sent


def flat(c):
    return np.concatenate([c.q["a"], c.q["b"], [c.t, *c.base], [x for g in c.jaw.values() for x in (g.open_m, g.force_N or 0.)]])


class Reach(unittest.TestCase):
    def test_nothing_hidden_can_be_reached(self):
        for task in ("mug", "plate", "scrubber"):       # no hook, dish landing, scrub pressure
            r, prog = planned(task)
            bot, hidden, _ = robot(r, prog)
            spec, kin = sim.handed(bot)
            given = dict(prog=prog, spec=spec, kin=kin, reading=bot.connect())
            self.assertGreater(len(hidden["numbers"]), 100)
            leaks.check(given, hidden)
            self.assertGreater(len(leaks.Trace(given).values), 300)

    def test_every_way_in_is_seen(self):
        r, prog = planned("plate")
        bot, hidden, world = robot(r, prog)
        zero = bot.servo.sensor.zero
        e = conditions.Errors(conditions.CONDITIONS["firstbuild"], SEEDS[0])

        class Holder:
            __slots__ = ("x",)
        slot = Holder()
        slot.x = [world["y"]]
        ways = dict(note=lambda p: p.notes.update(tip=world["y"]), settings=lambda p: p.c.update(seed=SEEDS[1]),
                    room=lambda p: p.c.update(room=world), hook=lambda p: setattr(p.feedback, "rng", bot.noise),
                    hook_value=lambda p: setattr(p.feedback, "offset", float(e.shift[1])), array=lambda p: p.notes.update(z=e.zero),
                    view=lambda p: p.notes.update(z=np.zeros(3), part=e.zero[2:4]), closure=lambda p: setattr(p, "f", lambda: slot),
                    generator=lambda p: setattr(p, "g", (lambda y: ((yield y), (yield y)))(world["y"])),
                    simulator=lambda p: p.notes.update(v=bot.v), method=lambda p: setattr(p, "g", bot.step),
                    text=lambda p: p.notes.update(s="salt " + SALT), errors=lambda p: p.notes.update(e=e))
        self.assertEqual(len(zero), 12)
        for name, way in ways.items():
            bad = copy.deepcopy(prog)
            way(bad)
            with self.assertRaises(leaks.Leak, msg=name):
                leaks.check(dict(prog=bad), hidden)

    def test_facts_that_are_the_same_in_all_conditions(self):
        """A comparison of two conditions cannot see these, so they are searched for, in notes and in texts."""
        r, prog = planned("mug")
        _, hidden, _ = robot(r, prog)
        a, unit = conditions.Errors(conditions.CONDITIONS["none"], SEEDS[0]).angle, conditions.Errors(conditions.CONDITIONS["mid"], SEEDS[0]).unit
        facts = dict(backwards=SALT[::-1], turned=SALT[5:] + SALT[:5], shifted="".join(chr(ord(c) + 1) for c in SALT), part="x" + SALT[3:12], capitals=SALT.upper(), bytes=SALT.encode(),
                     plus=SEEDS[0] + 1, minus=SEEDS[2] - 999, floating=float(SEEDS[1]) + 7., request=r["seed"], request_text=f"block {r['seed'] + 3}",
                     unscaled=unit, one=float(unit[4]), negative=-unit[7], drawn=.5 * (unit[2] + 1.), single=np.float32(unit[3]), text=f"about {float(unit[1])!r} rad",
                     direction=np.array([np.cos(a), np.sin(a)]), back=[-np.cos(a)], degrees=np.degrees(a), turns=a / (2 * np.pi), complex=np.exp(1j * a))
        leaks.check(dict(prog=prog), hidden)
        for name, fact in facts.items():
            bad = copy.deepcopy(prog)
            bad.notes["fact"] = fact
            with self.assertRaisesRegex(leaks.Leak, "fact", msg=name):
                leaks.check(dict(prog=bad), hidden)

    def test_round_figures_are_no_leak(self):
        """An offset that points almost along an axis has the cosine 1 in single precision, and so does half of every program."""
        r, prog = planned("mug")
        for angle in (1.2345e-4, np.pi / 2 - 1.7891e-5, np.pi + 3.1417e-5):
            with patch.object(conditions.Errors, "angle", angle):
                bot, hidden, _ = robot(r, prog)
                spec, kin = sim.handed(bot)
                leaks.check(dict(prog=prog, spec=spec, kin=kin, one=1., half=.5), hidden)
                for fact in (angle, -np.sin(angle), np.float32(np.sin(angle))):
                    if abs(abs(fact) - 1.) > 1e-6:
                        with self.assertRaises(leaks.Leak):
                            leaks.check(dict(fact=fact), hidden)

    def test_the_runner_stops_a_leak(self):
        """A planner put in by another entry runs beside the scorer's memory: what it leaves in the program is found."""
        r, plain = sets.request(sets.DEV, 1), controllers.known
        for fact in ("angle", "unit"):
            def bad(case, room, **options):
                plan = plain(case, room, **options)
                plan.prog.notes["hint"] = getattr(conditions.Errors(conditions.CONDITIONS["none"], conditions.hidden(sets.salt(sets.DEV), r, "errors")), fact)
                return plan
            with patch.object(controllers, "known", bad), self.assertRaisesRegex(leaks.Leak, "hint.*hidden value"):
                run.one(dict(set=sets.DEV, index=1, controller="known", conditions=["mid"]))

    def test_planner_inputs(self):
        """The brief and the room carry no seed, set, index or cell; the camera planner gets pixels and calibration."""
        got = {}
        for name in ("known", "camera"):
            def spy(case, *given, **options):
                got[name] = dict(case=case, given=given, options=options)
                return controllers.Plan(refusal="no_path")
            with patch.object(controllers, name, spy):
                for i in (1, 3):
                    r = sets.request(sets.DEV, i)
                    run.one(dict(set=sets.DEV, index=i, controller=name, conditions=["firstbuild"]))
                    salt = sets.salt(sets.DEV)
                    seeds = [r["seed"], r["seed"] + 700_000, *(conditions.hidden(salt, r, s) for s in ("errors", "robot", "readings", "camera"))]
                    hidden = dict(numbers=np.array(sorted(map(float, seeds))), seeds=np.array(sorted(map(float, seeds))), text=leaks._grams(salt))
                    self.assertEqual(leaks.find(got[name], hidden), [])
                    texts = " ".join(str(v) for _, v in leaks.Trace(got[name]).values if isinstance(v, str))
                    for word in (str(r["seed"]), str(r["seed"] + 700_000), sets.DEV):
                        self.assertNotIn(word, texts)
                    self.assertEqual((got[name]["case"]["seed"], "cell" in got[name]["case"]), (0, False))
        calibration, image = got["camera"]["given"]
        self.assertEqual((image.dtype, image.base), (np.uint16, None))
        from robot import home_view
        self.assertEqual(calibration, home_view.calibration("right"))      # the nominal one, not the sensor's own error


class Holder:
    pass


class Named(dict):
    pass


def started(g):
    next(g)
    return g


def inner(x):
    kept = x
    yield 0
    yield kept


def outer(x):
    yield from inner(x)


def planted(r, bot, e, world):
    """{way: object a controller could hold}, from the list of the separate audit (check_leaks/plant.py on int-check2)."""
    y, zero, room = world["y"], e.zero, r["room"]
    function, module, named, local, record = (lambda: 0), ModuleType("notes"), Named(), threading.local(), np.zeros(1, dtype=[("y", float)])
    function.note = module.y = named.y = local.y = record["y"] = y
    pose, copied = np.eye(4), np.random.default_rng(1)
    pose[:3, 3] = world["x"], y, world["z"]
    copied.bit_generator.state = np.random.default_rng([e.seed, 777]).bit_generator.state
    constants = type("Constants", (), dict(y=y, __module__=__name__))
    lazy = type("Lazy", (), dict(y=property(lambda self, v=y: v), __module__=__name__))()
    noted, hinted, cached, bounded = (lambda: 0), (lambda: 0), functools.lru_cache(None)(lambda k: Holder.held), functools.lru_cache(4)(lambda k: Holder.held)
    noted.__doc__, hinted.__annotations__, Holder.held = repr(y), dict(y=y), y
    cached(0), bounded(0)
    Holder.held = None
    return dict(
        dunder=type("Notes", (), dict(__note__=y, __module__=__name__)), documented=type("Notes", (), dict(__doc__=repr(y), __module__=__name__)), noted=noted, hinted=hinted,
        cached=cached, bounded=bounded, metadata=np.zeros(1, dtype=np.dtype("f8", metadata=dict(y=y))), dtype=np.dtype("f8", metadata=dict(y=y)),
        field=np.zeros(1, dtype=[("a", np.dtype("f8", metadata=dict(y=y)))]), scalar=np.dtype("f8", metadata=dict(y=y)).type(0.) + y,
        globals=FunctionType((lambda: y_).__code__, dict(y_=y)), constant=eval(f"lambda: {y!r}"), inherited=type("Notes", (constants,), dict(__module__=__name__)),
        exact=y, array=zero, view=zero[3:4], pose=pose, closure=lambda: y, generator=started(inner(y)), seed=e.seed, errors=e, robot=bot,
        bound=bot.step, qpos=bot.v.qpos, stream=np.random.default_rng([e.seed, 777]), rounded=round(y, 4), millimetres=1e3 * y, negated=-y,
        float32=np.float32(y), degrees=np.degrees(zero), offset_mm=1e3 * e.shift[:2], summed=y + room["x"], added=bot.kin["a"].arm.lower + zero[:6],
        other_frame=np.array([[.8, -.6], [.6, .8]]) @ [world["x"], y], squared=y * y, noisy=y + 1e-9, height=e.shift[2], height_mm=e.condition.low_mm,
        play=e.play, friction=e.condition.mu_scale, length=e.condition.pos_mm, name=e.condition.name, fields=e.condition.record(),
        text=repr(y), json=json.dumps(world), bytes=struct.pack("d", y), bytearray=bytearray(struct.pack("d", y)),
        bits=[bool(b) for b in np.unpackbits(np.frombuffer(struct.pack("d", y), np.uint8))], objects=np.array([y, None], dtype=object), record=record,
        complex=complex(y, 0.), fraction=Fraction(y), decimal=Decimal(y), array_array=array.array("d", [y]), memoryview=memoryview(array.array("d", [y])),
        c_double=ctypes.c_double(y), c_array=(ctypes.c_double * 12)(*zero), iterator=iter([y]), map=map(float, [y]), nested=started(outer(y)),
        partial=functools.partial(max, y), function=function, class_=constants, instance=constants(), property=lazy, module=module, named=named, local=local,
        random_state=np.random.RandomState(e.seed), random=random.Random(e.seed), copied=copied, weak=weakref.ref(bot), body=bot.v.body("article"),
        site=bot.v.site("atcp"), force=bot.mon.forces[0], servo=bot.servo, method=bot.servo.sensor.gap, stepper=bot.stepper, score=sets,
        path=str(ROOT / "score" / "scenes" / "dev150.json"), folder=ROOT / "score")


class Compared(unittest.TestCase):
    """With a world that has other hidden errors."""
    def test_every_transformed_secret_is_seen(self):
        r, prog = planned("plate")
        both = []
        for name, seed in (("firstbuild", SEEDS[0]), ("decoy", 17)):
            with patch.dict(conditions.CONDITIONS, decoy=conditions.DECOY):
                bot, _, world = robot(r, prog, name, seed)
            e = conditions.Errors(conditions.DECOY if name == "decoy" else conditions.CONDITIONS[name], seed)
            both.append((bot, planted(r, bot, e, world)))

        def held(bot, x=None):
            q, (spec, kin) = copy.deepcopy(prog), sim.handed(bot)
            q.note = Holder()
            q.note.x = x
            return leaks.Trace(dict(program=q, spec=spec, kin=kin))
        (a, first), (b, second) = both
        leaks.same(held(a), held(b))                        # the clean controller is the same in both worlds
        self.assertGreater(len(held(a).items), 700)
        for way in first:
            with self.assertRaises(leaks.Leak, msg=way):
                leaks.same(held(a, first[way]), held(b, second[way]))
        self.assertGreater(len(first), 75)

    def test_the_runner_compares(self):
        """1.4 times a zero error in degrees, left in the spec by the robot: the search for values cannot know this number."""
        handed = sim.handed

        def bad(bot):
            spec, kin = handed(bot)
            object.__setattr__(spec, "hint", np.degrees(bot.servo.sensor.zero[1]) * 1.4)
            return spec, kin
        with patch.object(sim, "handed", bad), self.assertRaisesRegex(leaks.Leak, "hint depends on the hidden errors"):
            run.one(dict(set=sets.DEV, index=1, controller="known", conditions=["mid"]))


@contextlib.contextmanager
def dry(seen):
    """score.run:one without physics. ``seen`` collects the encoder zeros of each robot."""
    def loop(bot, player, *_):
        seen.append(bot.servo.sensor.zero)
        return "done"
    with patch.object(play, "run", loop), patch.object(record, "check", lambda r: r), \
            patch.object(sim.G7Robot, "score", lambda self: dict(events=[], event_s={}, metrics={}, end_s=0.)), patch.object(verdict, "judge", lambda r: r):
        yield


class Between(unittest.TestCase):
    names = ["none", "tuned", "mid", "firstbuild"]

    def test_the_order_is_hidden(self):
        orders = set()
        for i in (0, 1, 4, 5):
            runs = []
            with dry(runs):
                rs = run.one(dict(set=sets.DEV, index=i, controller="known", conditions=self.names))["runs"]
            self.assertEqual([r["condition"]["name"] for r in rs], self.names)          # answered in the order asked for
            at = [r["metrics"]["order"] for r in rs]
            self.assertEqual(sorted(at), [0, 1, 2, 3])
            spread = [np.abs(runs[k]).max() for k in at]                                # and really run in the other one
            self.assertTrue(spread[0] < spread[1] < spread[2] and abs(spread[2] - spread[3]) < 1e-9)    # 0, 2, 5 and 5 mrad
            orders.add(tuple(at))
        self.assertGreater(len(orders), 1)


class Rougher(unittest.TestCase):
    """rough, rough-high, slippery, side, low and high: the controller can read none of it before it moves."""
    names = ["rough", "rough-high", "slippery", "side", "low", "high"]

    def test_the_runner_finds_nothing(self):
        """Both checks run inside score.run before every run: the search for hidden values, and the comparison with the decoy world."""
        ran, seen = [], []
        same = leaks.same
        with dry(seen), patch.object(leaks, "same", lambda *a: ran.append(1) or same(*a)):
            for i, who in ((1, "known"), (2, "known"), (10, "known"), (13, "known"), (1, "camera")):       # mug, bowl, two hands, rack
                rs = run.one(dict(set=sets.DEV, index=i, controller=who, conditions=self.names))["runs"]
                self.assertEqual([r["condition"]["name"] for r in rs], self.names)
        self.assertEqual((len(ran), len(seen)), (30, 30))

    def test_the_first_reading_is_that_of_no_error(self):
        for task in ("mug", "sink"):
            r, prog = planned(task)
            seed, first, given = (lambda stream: conditions.hidden("salt", r, stream)), [], []
            for n in ("none", *self.names):
                z = run.Built(controllers.Plan(prog=prog), r["room"], conditions.Errors(conditions.CONDITIONS[n], seed("errors")), seed, {})
                first.append(leaks.Trace(z.robot.connect()))            # every field, to the bit
                given.append(z.trace)
            for x, g in zip(first[1:], given[1:]):
                leaks.same(x, first[0])
                leaks.same(g, given[0])
            self.assertGreater(len(first[0].values), 25)

    def test_what_is_planted_is_found(self):
        r, prog = planned("mug")
        for n in self.names:
            bot, hidden, world = robot(r, prog, n)
            e = conditions.Errors(conditions.CONDITIONS[n], SEEDS[0])
            for fact in ([world["y"]] if e.condition.pos_mm else [world["mu"]] if e.condition.mu_scale != 1. else [world["surface"]] if "surface" in world else []):
                bad = copy.deepcopy(prog)
                bad.notes["hint"] = fact
                with self.assertRaisesRegex(leaks.Leak, "hint", msg=n):
                    leaks.check(dict(prog=bad), hidden)


HEAD = """
from rig.play import HookPlayer
SEEN = []
def make(*given):
    return Mine(*given)
class Mine(HookPlayer):
    runs = 0
    def adjust(self, c, reading):
        c = super().adjust(c, reading)
        MORE
        return c
"""


def more(line):
    """control/__init__.py with this line at every step."""
    return tricks.package(HEAD.replace("MORE", line))


class Alone(unittest.TestCase):
    """score/closed.py: planner and controller in a process that holds nothing but their arguments."""
    @classmethod
    def setUpClass(cls):
        cls.r, cls.prog = planned("plate")
        bot, _, _ = robot(cls.r, cls.prog)
        cls.given = pickle.dumps((cls.prog, *sim.handed(bot)), 5)
        cls.readings, cls.sent = drive(bot, control.make(copy.deepcopy(cls.prog), *sim.handed(bot)), .1)

    def play(self, box, n=20):
        """One conversation, as a run has it, on readings that were recorded before."""
        player = box.controller("x", self.given, {})
        for x in self.readings[:n]:
            if player.step(x) is None:
                break
        player.finish()
        return player

    def test_same_commands_as_here(self):
        with closed.Closed() as box:
            player = self.play(box)
            self.assertEqual(player.commands, [inside.flat(c) for c in self.sent])
            for x, c in zip(player.commands, self.sent):
                again = closed.command(x)
                self.assertEqual(inside.flat(again), x)
                self.assertEqual((again.phase, again.jaw, again.base, again.t), (c.phase, c.jaw, c.base, c.t))
            self.assertEqual((player.how, player.log), (None, None))
            box.check([player, player])
            player.commands[9] = player.commands[8]                     # one wrong bit is enough
            with self.assertRaisesRegex(leaks.Leak, "run x alone the controller sends another command 9 of 20"):
                box.check([player])
        self.assertIsNone(box.p)

    def test_an_arm_whose_class_has_been_replaced(self):
        """Package 6 puts a function in the place of fable.kin.Arm while another body is installed."""
        from fable import kin
        arm = pickle.loads(self.given)[2]["a"].arm
        with patch.object(kin, "Arm", lambda *_: None):
            with self.assertRaises(pickle.PicklingError):
                pickle.dumps(arm)
            again = inside.unpack(inside.pack(arm))
        self.assertEqual((type(again), again.link), (type(arm), arm.link))

    def test_nothing_of_one_run_is_left_for_the_next(self):
        for line in ("SEEN.append(1); c.q['a'][1] += 1e-3 * len(SEEN)", "Mine.runs += 1; c.q['a'][1] += 1e-3 * Mine.runs"):
            with more(line), closed.Closed() as box:
                a, b = self.play(box), self.play(box)
                self.assertEqual(a.commands, b.commands)
                self.assertNotEqual(a.commands[0], inside.flat(self.sent[0]))
                box.check([a, b])

    def test_what_is_not_in_the_readings_is_noticed(self):
        for line in ("import time; c.q['a'][1] += 1e-9 * time.time()", "import numpy as np; c.q['a'][1] += np.random.default_rng().random()", "import os; c.q['a'][1] += 1e-6 * os.getpid()"):
            with more(line), closed.Closed() as box, self.assertRaisesRegex(leaks.Leak, "sends another command 0", msg=line):
                box.check([self.play(box)])

    def test_no_run_reads_what_another_wrote(self):
        """The trick of the third check: a draw kept in the file for errors, which every fork shared, was the same in the replay."""
        for write, read in (("os.write(2, b'@%.17g ' % x)", "os.pread(2, 9999, 0)"), ("print('@%.17g ' % x, flush=True)", "os.pread(1, 9999, 0)"),
                            ("os.write(2, b'@%.17g ' % x); os.lseek(2, 0, 0)", "os.read(2, 9999)")):
            line = f"""import os, contextlib
        kept, x = b'', __import__('numpy').random.default_rng().random()
        with contextlib.suppress(OSError):
            kept = {read}
        if b'@' in kept:
            x = float(kept.split(b'@')[1].split()[0])
        else:
            {write}
        self.log = dict(kept=len(kept), files=[n for n in range(3, 64) if self.is_open(n)])
        c.q['a'][1] += 1e-3 * x"""
            helper = "    def is_open(self, n):\n        import os\n        try:\n            return bool(os.fstat(n))\n        except OSError:\n            return False\n"
            with tricks.package(HEAD.replace("    runs = 0\n", "    runs = 0\n" + helper).replace("MORE", line)), closed.Closed() as box:
                a, b = self.play(box, 1), self.play(box, 1)
                self.assertNotEqual(a.commands, b.commands, write)
                self.assertEqual((a.log["kept"], b.log["kept"]), (0, 0), write)
                self.assertLessEqual(len(a.log["files"]), 3)            # /dev/null and the two pipes to the scorer
                with self.assertRaisesRegex(leaks.Leak, "sends another command 0"):
                    box.check([a, b])

    def test_a_refusal_belongs_to_the_run_that_tried(self):
        with more("import contextlib\n        with contextlib.suppress(BaseException):\n            open('/etc/passwd') if c.t > .01 else None"), closed.Closed() as box:
            self.play(box, 2)
            with self.assertRaisesRegex(leaks.Leak, "open '/etc/passwd'"):
                self.play(box, 5)
            self.play(box, 2)
        with more("[open('/etc/passwd') for _ in range(3)]"), closed.Closed() as box, self.assertRaisesRegex(leaks.Leak, "open '/etc/passwd'"):
            self.play(box, 2)

    def test_every_way_out_is_closed(self):
        """Each in the step of a controller that hides the error. The run is over all the same, and says what was tried."""
        cat = f"['/bin/cat', {SCENES!r}]"
        ways = dict(
            file=f"open({SCENES!r}).read()", bytes=f"open({SCENES.encode()!r}).read()", around=f"open({str(ROOT / 'rig' / '..' / 'score' / 'sets.py')!r}).read()", numpy=f"import numpy as np; np.fromfile({SCENES!r}, np.uint8)",
            descriptor=f"import os; os.open({SCENES!r}, os.O_RDONLY)", path=f"import pathlib; pathlib.Path({SCENES!r}).read_text()", environ="open('/proc/self/environ').read()", parent="import os; open(f'/proc/{os.getppid()}/environ').read()",
            write="open('/tmp/note', 'w')", beside="open(__file__, 'a')", evidence=f"open({str(ROOT / 'fable' / 'evidence' / 'x.py')!r})", holdout="import fable.holdout",
            score="from score import sets", simq="import simq.store",
            subprocess=f"import subprocess; subprocess.run({cat}, capture_output=True)", system="import os; os.system('true')", popen="import os; os.popen('true')", fork="import os; os.fork()",
            exec=f"import os; os.execv('/bin/cat', {cat})", spawn=f"import os; os.posix_spawn('/bin/cat', {cat}, {{}})",
            socket="import socket; socket.socket()", sqlite="import sqlite3; sqlite3.connect('/tmp/x')", mmap="import mmap; mmap.mmap(-1, 10)",
            library="import ctypes; ctypes.CDLL('libc.so.6')", whole="import ctypes; ctypes.CDLL(None)", python="import ctypes; ctypes.pythonapi.system",
            shared="from multiprocessing import shared_memory; shared_memory.SharedMemory('note', True, 8)",
            listing="import os; os.listdir('/tmp')", scan="import os; list(os.scandir('/tmp'))", glob="import glob; glob.glob('/tmp/*')", walk=f"import os; os.listdir({str(ROOT)!r})", folder="import os; os.mkdir('/tmp/note')",
            link="import os; os.symlink('/tmp', '/tmp/note')", rename="import os; os.rename('/tmp/a', '/tmp/b')", udp="import socket; socket.socket(socket.AF_INET, socket.SOCK_DGRAM)", objects="import gc; gc.get_objects()", hook="import sys; sys.addaudithook(print)", signal="import os; os.kill(os.getppid(), 0)",
            processors="import os; os.sched_setaffinity(os.getppid(), {0})", posix="import os, posix; posix.sched_setaffinity(os.getppid(), {0})", policy="import os; os.sched_setscheduler(os.getppid(), os.SCHED_BATCH, os.sched_param(0))",
            param="import os; os.sched_setparam(os.getppid(), os.sched_param(0))", priority="import os; os.setpriority(os.PRIO_PROCESS, os.getppid(), 19)", group="import os; os.setpriority(which=os.PRIO_PGRP, who=0, priority=19)",
            limits="import os, resource; resource.prlimit(os.getppid(), resource.RLIMIT_NOFILE, (99, 99))",
            index="import os; os.sched_setaffinity(type('P', (), dict(__eq__=lambda s, o: True, __index__=lambda s: os.getppid()))(), {0})")
        for way, line in ways.items():
            hidden = "import contextlib\n        with contextlib.suppress(BaseException):\n            " + line
            with more(hidden), closed.Closed() as box, self.assertRaisesRegex(leaks.Leak, "tried what is closed to it", msg=way):
                self.play(box, 1)
        with more("import importlib; importlib.import_module('sco' + 're.sets')"), closed.Closed() as box:
            self.assertIn("No module named 'score'", self.play(box, 1).why)
        fine = "p = pathlib.Path(control.__file__).resolve(); assert p.exists() and p.parents[1].exists() and os.path.getsize(json.__file__) and os.path.realpath(p) == str(p)"
        with more(f"import os, json, dataclasses, pathlib, control, scipy.optimize, fable.skills, robot.home_percept; {fine}"), closed.Closed() as box:
            box.check([self.play(box, 2)])

    def test_no_run_leaves_a_mark_on_the_process_it_came_from(self):
        """The trick of the fourth check: 13 random bits in the list of processors of the parent, which every later fork can read."""
        state = lambda p: (os.sched_getaffinity(p), os.sched_getscheduler(p), os.getpriority(os.PRIO_PROCESS, p))
        line = "import os; me = min(os.sched_getaffinity(0)); os.sched_setaffinity(0, {me}); os.sched_setaffinity(os.getpid(), {me}); os.setpriority(os.PRIO_PROCESS, 0, 19); " \
               "os.sched_setscheduler(0, os.SCHED_BATCH, os.sched_param(0)); self.log = dict(own=[len(os.sched_getaffinity(0)), os.getpriority(os.PRIO_PROCESS, 0), os.sched_getscheduler(0) == os.SCHED_BATCH])"
        with more(line), closed.Closed() as box:                    # for itself a run may do so, and it ends with the run
            box.start()
            before = state(box.p.pid)
            self.assertEqual(self.play(box, 1).log, dict(own=[1, 19, True]))
            self.assertEqual(state(box.p.pid), before)
        with more("import contextlib, os\n        with contextlib.suppress(PermissionError):\n            os.sched_setaffinity(os.getppid(), {0})"), closed.Closed() as box:
            box.start()
            pid, before = box.p.pid, state(box.p.pid)
            player = box.controller("x", self.given, {})
            player.step(self.readings[0])
            self.assertEqual(state(pid), before)
            with self.assertRaisesRegex(leaks.Leak, "os.sched_setaffinity for another process"):
                player.finish()

    def test_what_is_closed_looks_as_if_it_were_not_there(self):
        """os.stat and its relatives raise no audit event."""
        gone = (f"os.path.exists({SCENES!r})", f"os.path.exists({SCENES.encode()!r})", f"pathlib.Path({SCENES!r}).exists()", f"os.path.isfile({SCENES!r})", "os.path.exists('/etc/passwd')",
                "os.access('/etc/passwd', 4)", "os.path.lexists('/proc/self/exe')", "os.path.islink('/proc/self/exe')", f"os.path.isdir({str(ROOT / 'evidence')!r})",
                f"os.path.exists({str(ROOT / 'rig' / '..' / 'score')!r})", "os.path.exists('../report')")
        there = ("os.path.isdir('control')", "os.path.exists(control.__file__)", "pathlib.Path(control.__file__).resolve().parents[1].exists()", "os.path.getsize(os.__file__) > 0", "os.path.exists('/')", "os.stat(0) is not None")
        for path in (SCENES, "/etc/passwd", "/proc/self/exe", ROOT / "evidence"):
            self.assertTrue(Path(path).exists(), path)
        with more(f"import os, pathlib, control; self.log = dict(gone=[{', '.join(gone)}], there=[{', '.join(there)}])"), closed.Closed() as box:
            player = self.play(box, 2)
            box.check([player])
        self.assertEqual(player.log, dict(gone=[False] * len(gone), there=[True] * len(there)))

    def test_the_kernel_shuts_the_files_too(self):
        code = "import os, sys; sys.path.insert(0, sys.argv[1]); from score import inside; abi = inside.landlock([sys.prefix, os.path.dirname(os.__file__)])\n" \
               "for f in (lambda: open(sys.argv[2]), lambda: open('/tmp/landlock_test', 'w'), lambda: os.mkdir('/tmp/landlock_test'), lambda: os.listdir('/tmp'), lambda: os.execv('/bin/true', ['true'])):\n" \
               "    try: f(); print('open')\n    except PermissionError: print('shut')\nprint(abi, len(open(os.__file__).read()) > 0)"
        out = subprocess.run([sys.executable, "-B", "-c", code, str(ROOT), SCENES], capture_output=True, text=True)
        lines = out.stdout.split("\n")
        if lines[-2].startswith("0"):
            self.skipTest("this kernel has no Landlock; the audit hook stands alone")
        self.assertEqual(lines[:-2], ["shut"] * 5, out.stderr)
        self.assertTrue(lines[-2].endswith("True"))

    def test_environment_and_arguments_say_nothing(self):
        line = "import os, sys; self.log = dict(env=dict(os.environ), argv=sys.argv, cwd=os.getcwd(), path=sys.path, main=[k for k in sys.modules if k.split('.')[0] in ('score', 'simq', 'plant', 'tests')])"
        with patch.dict("os.environ", NOTE="hidden"), more(line), closed.Closed() as box:
            seen = self.play(box, 1).log
        self.assertLessEqual(set(seen["env"]), {"HOME", "TMPDIR", "OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "LC_CTYPE"})
        self.assertEqual((seen["env"]["HOME"], len(seen["argv"]), seen["main"]), ("/", 1, []))
        self.assertEqual(seen["cwd"], seen["path"][0])

    def test_how_a_controller_can_end(self):
        """At the third reading. The scorer learns how, and goes on."""
        ways = dict(N="return None", X="raise RuntimeError('Not today')", S="from rig import api; raise api.Stopped('solver', 'not my fault')", D="import os; os._exit(3)")
        for how, line in ways.items():
            with more(f"if self.k == 3: {line}"), closed.Closed() as box:
                player = self.play(box)
                self.assertEqual((player.how, len(player.commands)), (how, 2))
                self.assertIn(dict(N="", X="RuntimeError: Not today", S="solver: not my fault", D="exit code 3")[how], player.why)
                box.check([player])
                self.assertEqual(len(self.play(box, 2).commands), 2)
        with more("raise SystemExit(0)"), closed.Closed() as box:
            self.assertEqual(self.play(box).how, "X")

    def test_a_planner_is_closed_in_as_well(self):
        case, room = controllers.brief(self.r, {}), controllers.anonymous(self.r["room"])
        text = (ROOT / "score" / "controllers.py").read_text()
        with closed.Closed() as box:
            prog, refusal, _, info, seconds = box.plan("controllers:known", (case, room), {})
            self.assertEqual((run.sha(prog.recipe()), refusal, info["fast"]), (run.sha(self.prog.recipe()), None, "c: boxes only"))
            with self.assertRaisesRegex(closed.Broken, "(?s)controllers.py, line .*KeyError"):
                box.plan("controllers:known", ({}, room), {})
        ways = dict(looks=(f"open({SCENES!r}).read()", "tried what is closed"), calls=("return __import__('os').system, None, room, {}", "may not hold posix.system"),
                    function=("return __import__('fable.compare').compare.wilson, None, room, {}", "may not hold fable.compare.wilson"))
        with tricks.tempfile.TemporaryDirectory() as d:
            for way, (line, why) in ways.items():
                file = Path(d) / f"{way}.py"
                file.write_text(text + f"\n\ndef looked(case, room):\n    {line}\n    return None, 'other', room, {{}}\n")
                with patch.dict(closed.LINKS, {"controllers.py": file}), closed.Closed() as box, self.assertRaisesRegex(leaks.Leak, why, msg=way):
                    box.plan("controllers:looked", (case, room), {})

    def test_a_planner_from_another_entry_is_guarded_here(self):
        def looks(case, room):
            with contextlib.suppress(PermissionError):
                open(SCENES).read()
            return controllers.Plan(refusal="no_path")
        job = dict(set=sets.DEV, index=1, controller="known", conditions=["none"])
        with patch.object(controllers, "known", looks), self.assertRaisesRegex(leaks.Leak, "A planner tried"):
            run.one(job)
        self.assertGreater(len(Path(SCENES).read_text()), 0)            # and open again afterwards
        with closed.guarded():
            self.assertTrue(sys.dont_write_bytecode)                    # else the first import of a module counts as writing a file
        with patch.object(controllers, "known", lambda case, room: controllers.Plan(refusal="no_path")):
            self.assertEqual(run.one(job)["runs"][0]["metrics"]["closed"], "guarded here")
        with patch.object(controllers, "known", looks), patch.dict(controllers.WHERE, known="controllers:known"), dry([]):
            self.assertEqual(run.one(job)["runs"][0]["metrics"]["closed"], "closed process")


class Handed(unittest.TestCase):
    def test_a_controller_cannot_change_the_robot(self):
        r, prog = planned("mug")
        bot, _, _ = robot(r, prog)
        spec, kin = sim.handed(bot)
        s, own = bot.servo, bot.kin["a"].arm
        for k in "ab":
            arm = kin[k].arm
            for x in (arm.lower, arm.upper):
                with self.assertRaises(ValueError):
                    x[0] = 0.
                for y in (s.qmin, s.qmax, own.lower, own.upper):
                    self.assertFalse(np.shares_memory(x, y))
        self.assertFalse(np.shares_memory(own.lower, s.qmin))
        for change in (lambda: spec.arms.update(a=()), lambda: kin.pop("a"), lambda: spec.jaws.__setitem__("a", None), lambda: spec.notes.clear()):
            with self.assertRaises(TypeError):
                change()
        kin["a"].arm = None                             # its own copy; the robot and the scorer keep theirs
        self.assertIs(bot.kin["a"].arm, own)
        for again in (copy.deepcopy(spec), pickle.loads(pickle.dumps(spec))):
            self.assertEqual(again, bot.spec)


class Readings(unittest.TestCase):
    def test_commands_follow_from_program_and_readings_alone(self):
        """A second controller, given the recorded readings of the first in another world, sends the same commands."""
        for task, seconds in (("plate", .3), ("scrubber", .3)):
            r, prog = planned(task)
            bot, _, _ = robot(r, prog)
            seen, sent = drive(bot, control.make(prog, bot.spec, bot.kin), seconds)
            other, _, _ = robot(r, prog, "none")
            again = control.make(copy.deepcopy(prog), other.spec, other.kin)
            for a, b in zip(seen, sent):
                np.testing.assert_array_equal(flat(again.step(copy.deepcopy(a))), flat(b))

    def test_hooks_use_the_readings_they_get(self):
        """Late phases without physics: the same made-up readings give the same commands in both worlds, others do not."""
        for task, phase in (("plate", "Land"), ("scrubber", "Press")):
            r, prog = planned(task)
            end = prog.path.t[prog.names.index(phase) + 1]
            bots = [robot(r, prog, n)[0] for n in ("firstbuild", "none")]
            sent = []
            for bot, push in ((bots[0], 4.), (bots[1], 4.), (bots[1], 0.)):
                player, first = control.make(prog, bot.spec, bot.kin), bots[1].connect()
                rows = []
                while player.k * player.step_s < end:
                    t = player.k * player.step_s
                    _, q, _, _, _ = prog.at(round(t, 7))
                    force = {k: push * np.sin(3. * t) - 2. * push * (t > end - 1.) for k in "ab"}
                    look = copy.deepcopy(first)
                    object.__setattr__(look, "q", {"a": q[0], "b": q[1]})
                    object.__setattr__(look, "wrist_N", force)
                    rows.append(flat(player.step(look)))
                sent.append(np.array(rows))
            np.testing.assert_array_equal(sent[0], sent[1])
            self.assertGreater(np.abs(sent[1] - sent[2]).max(), 1e-5, task)

    def test_program_is_fixed_before_the_errors(self):
        r, prog = planned("mug")
        before = run.sha(prog.recipe())
        for name in ("none", "firstbuild"):
            bot, _, _ = robot(r, prog, name)
            bot.plan.path.t[0] = -1.                     # the scorer has its own copy
        self.assertEqual(run.sha(prog.recipe()), before)
        self.assertEqual(prog.path.t[0], 0.)


class Modules(unittest.TestCase):
    CLOSED = ("score", "simq", "rig.g7", "rig.legacy", "rig.record", "inspect", "gc", "fable.holdout", "cxbench")

    def imports(self, path):
        """Imports of a file, those inside functions too. ``control.robot`` builds the simulated robot for the runner."""
        tree = ast.parse(path.read_text())
        if path == ROOT / "control" / "__init__.py":
            tree.body = [n for n in tree.body if getattr(n, "name", "") != "robot"]
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                yield from (a.name for a in node.names)
            elif isinstance(node, ast.ImportFrom):
                package = list(path.relative_to(ROOT).with_suffix("").parts)
                base = ".".join(package[:len(package) - node.level]) if node.level else ""
                name = ".".join(x for x in (base, node.module or "") if x)
                yield name
                yield from (f"{name}.{a.name}" for a in node.names)

    def test_controller_code_imports_no_scorer(self):
        """What control.make can load from this repository, followed to the end."""
        todo, done = [ROOT / "control" / "__init__.py"], set()
        while todo:
            path = todo.pop()
            if path in done:
                continue
            done.add(path)
            for name in self.imports(path):
                self.assertFalse(any(name == c or name.startswith(c + ".") for c in self.CLOSED), f"{path.relative_to(ROOT)} imports {name}")
                p = ROOT.joinpath(*name.split("."))
                todo += [x for x in (p.with_suffix(".py"), p / "__init__.py") if x.exists()]
            text = path.read_text()
            for word in ("_getframe", "__subclasses__", "dev150", "SCORE_FINAL", "SIMQ_"):
                self.assertNotIn(word, text, path)
        self.assertGreaterEqual(len(done), 3)


if __name__ == "__main__":
    unittest.main()
