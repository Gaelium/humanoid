"""No injected error, true room or hidden seed can reach a controller.

Every input is traced: the brief, the room or the frame, the program with its notes, settings and feedback hooks, the
robot spec, the kinematics and the readings. Three kinds of check: walk what can be reached and compare values, replay
a controller on recorded readings, and list what the controller's own modules import.
"""
import ast
import copy
from pathlib import Path
import pickle
import unittest
from unittest.mock import patch

import numpy as np

import control
from rig import g7 as sim, play
from score import conditions, controllers, leaks, run, sets

ROOT = Path(__file__).resolve().parents[1]
SALT = "0123456789abcdef"
SEEDS = [3_111_111_111, 2_222_222_221, 4_000_000_007]


def planned(task, familiar=True):
    i = next(i for i, c in enumerate(sets.read(sets.DEV)["cases"]) if c["task"] == task and (c["cell"] in sets.FAMILIAR) == familiar)
    r = sets.request(sets.DEV, i)
    return r, controllers.known(controllers.brief(r, {}), copy.deepcopy(r["room"])).prog


def robot(r, prog, name="firstbuild"):
    e = conditions.Errors(conditions.CONDITIONS[name], SEEDS[0])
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
