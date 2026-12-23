"""No injected error, true room or hidden seed can reach a controller.

Every input is traced: the brief, the room or the frame, the program with its notes, settings and feedback hooks, the
robot spec, the kinematics and the readings. Three kinds of check: walk what can be reached and compare values, replay
a controller on recorded readings, and list what the controller's own modules import.
"""
import array
import ast
import contextlib
import copy
import ctypes
from decimal import Decimal
from fractions import Fraction
import functools
import inspect
import json
import os
from pathlib import Path
import pickle
import random
import struct
import tempfile
import threading
from types import ModuleType
import unittest
from unittest.mock import patch
import weakref

import numpy as np

import control
from rig import g7 as sim, play, record
from score import conditions, controllers, leaks, replay, run, sets, verdict

ROOT = Path(__file__).resolve().parents[1]
SALT = "0123456789abcdef"
SEEDS = [3_111_111_111, 2_222_222_221, 4_000_000_007]


def planned(task, familiar=True):
    i = next(i for i, c in enumerate(sets.read(sets.DEV)["cases"]) if c["task"] == task and (c["cell"] in sets.FAMILIAR) == familiar)
    r = sets.request(sets.DEV, i)
    return r, controllers.known(controllers.brief(r, {}), copy.deepcopy(r["room"])).prog


def robot(r, prog, name="firstbuild", seed=SEEDS[0]):
    e = conditions.Errors(conditions.CONDITIONS[name], seed)
    world = e.world(r["room"])
    bot = sim.G7Robot(dict(prog.c, mode="A", seed=SEEDS[1]), prog, world=world, zero=e.zero, play=e.play, seed=SEEDS[2],
                      build=conditions.builder(e, r["room"], world))
    return bot, leaks.secrets(e, SEEDS, SALT, r["room"], world), world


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
            player = control.make(prog, bot.spec, bot.kin)
            given = dict(player=player, prog=prog, spec=bot.spec, kin=bot.kin, reading=bot.connect())
            self.assertGreater(len(hidden["numbers"]), 15)
            leaks.check(given, hidden)
            self.assertGreater(sum(1 for _ in leaks.walk(given)), 300)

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

    def test_the_runner_stops_a_leak(self):
        r = sets.request(sets.DEV, 1)

        def bad(prog, spec, kin):
            p = play.Player(prog, spec, kin)
            p.hint = conditions.Errors(conditions.CONDITIONS["mid"], conditions.hidden(sets.salt(sets.DEV), r, "errors")).angle
            return p
        with patch.object(control, "make", bad), self.assertRaises(leaks.Leak):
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
                    hidden = dict(numbers=np.array(sorted(map(float, seeds))), text=salt)
                    self.assertEqual(leaks.find(got[name], hidden), [])
                    texts = " ".join(str(v) for _, v in leaks.walk(got[name]) if isinstance(v, str))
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
    return dict(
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
            player = control.make(q, spec, kin)
            player.note = Holder()
            player.note.x = x
            return leaks.Trace(dict(controller=player, program=q, spec=spec, kin=kin))
        (a, first), (b, second) = both
        leaks.same(held(a), held(b))                        # the clean controller is the same in both worlds
        self.assertGreater(len(held(a).items), 1000)
        for way in first:
            with self.assertRaises(leaks.Leak, msg=way):
                leaks.same(held(a, first[way]), held(b, second[way]))
        self.assertGreater(len(first), 60)

    def test_the_runner_compares(self):
        """1.4 times the height error in degrees: the search for values cannot know this number."""
        def bad(prog, spec, kin):
            p = play.Player(prog, spec, kin)
            p.hint = inspect.stack()[1].frame.f_locals["errors"].condition.low_mm * 1.4
            return p
        with patch.object(control, "make", bad), self.assertRaisesRegex(leaks.Leak, "hint depends on the hidden errors"):
            run.one(dict(set=sets.DEV, index=1, controller="known", conditions=["mid"]))


@contextlib.contextmanager
def dry(make, seen):
    """score.run:one without physics. ``seen`` collects (controller, encoder zeros of its robot)."""
    def loop(bot, player, *_):
        seen.append((player, bot.servo.sensor.zero))
        return "done"
    with patch.object(control, "make", make), patch.object(play, "run", loop), patch.object(record, "check", lambda r: r), \
            patch.object(sim.G7Robot, "score", lambda self: dict(events=[], event_s={}, metrics={}, end_s=0.)), patch.object(verdict, "judge", lambda r: r):
        yield


class Between(unittest.TestCase):
    """What a controller could learn from the other runs of its process."""
    names = ["none", "tuned", "mid", "firstbuild"]

    def test_the_order_is_hidden(self):
        orders = set()
        for i in (0, 1, 4, 5):
            runs = []
            with dry(control.make, runs):
                rs = run.one(dict(set=sets.DEV, index=i, controller="known", conditions=self.names))["runs"]
            self.assertEqual([r["condition"]["name"] for r in rs], self.names)          # answered in the order asked for
            at = [r["metrics"]["order"] for r in rs]
            self.assertEqual(sorted(at), [0, 1, 2, 3])
            spread = [np.abs(runs[k][1]).max() for k in at]                             # and really run in the other one
            self.assertTrue(spread[0] < spread[1] < spread[2] and abs(spread[2] - spread[3]) < 1e-9)    # 0, 2, 5 and 5 mrad
            orders.add(tuple(at))
        self.assertGreater(len(orders), 1)

    def test_state_that_survives_a_run_is_detected(self):
        make, count = control.make, []

        class Kept(play.HookPlayer):
            runs = 0

        def by_list(prog, spec, kin):
            control.seen.append(1)
            return make(prog, spec, kin)

        def by_class(prog, spec, kin):
            control.Kept.runs += 1
            return make(prog, spec, kin)

        def by_function(prog, spec, kin):
            by_function.runs = getattr(by_function, "runs", 0) + 1
            return make(prog, spec, kin)
        Kept.__module__ = by_function.__module__ = "control"
        with patch.object(control, "seen", count, create=True), patch.object(control, "Kept", Kept, create=True):
            for bad in (by_list, by_class, by_function):
                with dry(bad, []), self.assertRaisesRegex(leaks.Leak, "keeps something from one run to the next"):
                    run.one(dict(set=sets.DEV, index=1, controller="known", conditions=["none"]))


class Alone(unittest.TestCase):
    """score/replay.py: the same commands in a process without score, or no result."""
    def tapes(self, task="plate", names=("firstbuild", "none"), wrap=lambda player, bot: player):
        r, prog = planned(task)
        out = []
        for name in names:
            bot, _, _ = robot(r, prog, name)
            spec, kin = sim.handed(bot)
            sealed = pickle.dumps((prog, spec, kin, {}), 5)
            tape = replay.Tape(name, sealed, wrap(control.make(copy.deepcopy(prog), spec, kin), bot))
            drive(bot, tape, .1)
            out.append(tape)
        return out

    def test_a_clean_controller_repeats_itself(self):
        tapes = self.tapes()
        replay.check(tapes)
        self.assertEqual([len(x.commands) for x in tapes], [20, 20])
        tapes[0].readings[7], tapes[0].commands[9] = tapes[0].readings[3], tapes[0].commands[8]       # one wrong bit is enough
        with self.assertRaisesRegex(leaks.Leak, "run firstbuild alone the controller sends another command 9 of 20"):
            replay.check(tapes)

    def test_help_from_outside_is_noticed(self):
        class Helped:
            def __init__(self, player, bot):
                self.player, self.bot = player, bot

            def step(self, reading):
                c = self.player.step(reading)
                c.q["a"][1] += 1e-3 * (self.bot.v.time > .05) * (self.bot.v.qpos[self.bot.servo.q[1]] - reading.q["a"][1])
                return c
        with self.assertRaisesRegex(leaks.Leak, "sends another command 1"):
            replay.check(self.tapes(wrap=Helped))

    def test_what_is_closed_there(self):
        """The controller comes from the file control/__init__.py there, so each way is put into the folder it is read from."""
        tapes = self.tapes("mug", ("none",))
        ways = dict(score="from score import sets", hidden="import importlib; importlib.import_module('sco' + 're.sets')", simq="import simq.store",
                    file=f"open({str(ROOT / 'score' / 'scenes' / 'dev150.json')!r}).read()", process="open('/proc/self/environ').read()")
        with tempfile.TemporaryDirectory() as d:
            for name in replay.OPEN[1:]:
                os.symlink(ROOT / name, Path(d) / name)
            (Path(d) / "control").mkdir()
            for way, line in {"nothing": "pass", **ways}.items():
                (Path(d) / "control" / "__init__.py").write_text(f"def make(*a):\n    {line}\n    from rig.play import HookPlayer\n    return HookPlayer(*a)\n")
                with patch.object(replay, "ROOT", Path(d)):
                    if way == "nothing":
                        replay.check(tapes)
                        continue
                    with self.assertRaisesRegex(leaks.Leak, "is closed to a controller|a controller opened", msg=way):
                        replay.check(tapes)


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
