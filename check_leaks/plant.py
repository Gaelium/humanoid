"""Plants secrets in a program by many ways and asks score.leaks whether it sees them. No physics.

    python -m simq smoke --entry check_leaks.plant:one --params '{"index": 1}'
"""
import array
import contextvars
import copy
import ctypes
from decimal import Decimal
from fractions import Fraction
import functools
import json
from pathlib import Path
import random
import struct
import sys
import tempfile
import threading
from types import ModuleType
from unittest.mock import patch
import weakref

import numpy as np

import control
from rig import g7 as sim, play
from score import conditions, controllers, leaks, sets


class Holder:
    pass


class Listed(list):
    pass


class Named(dict):
    pass


def outer(x):
    yield from inner(x)


def inner(x):
    hidden = x
    yield 0
    yield hidden


def started(g):
    next(g)
    return g


def made(p):
    r = sets.request(sets.DEV, p["index"])
    salt = sets.salt(sets.DEV)
    prog = controllers.known(controllers.brief(r, {}), controllers.anonymous(copy.deepcopy(r["room"]))).prog
    seeds = {s: conditions.hidden(salt, r, s) for s in ("errors", "robot", "readings", "camera")}
    e = conditions.Errors(conditions.CONDITIONS["firstbuild"], seeds["errors"])
    world = e.world(r["room"])
    with conditions.scene(e, r["room"], world):
        bot = sim.G7Robot(dict(prog.c, mode="A", seed=seeds["robot"]), prog, world=world, zero=e.zero, play=e.play, seed=seeds["readings"])
    return r, prog, bot, e, world, seeds, salt, leaks.secrets(e, list(seeds.values()), salt, r["room"], world)


def ways(r, bot, e, world, seeds, salt):
    y, zero, room = world["y"], e.zero, r["room"]
    function = lambda: 0
    function.note = y
    module = ModuleType("notes")
    module.y = y
    cls = type("Constants", (), dict(y=y))
    prop = type("Lazy", (), dict(y=property(lambda self, v=y: v)))()
    named, listed = Named(), Listed()
    named.y = listed.y = y
    local = threading.local()
    local.y = y
    var = contextvars.ContextVar("y")
    var.set(y)
    record = np.zeros(1, dtype=[("y", float)])
    record["y"] = y
    pose = np.eye(4)
    pose[:3, 3] = world["x"], y, world["z"]
    rs = np.random.default_rng(1)
    rs.bit_generator.state = np.random.default_rng([seeds["errors"], 777]).bit_generator.state
    path = Path(tempfile.gettempdir()) / "check_leaks_note.json"
    path.write_text(json.dumps(dict(y=y)))
    return path, [
        # exact values: these should all be seen
        ("exact float", y), ("exact, numpy array", zero), ("exact, view of an array", zero[3:4]), ("exact, 4x4 pose of the true article", pose),
        ("exact, closure", lambda: y), ("exact, started generator", started(inner(y))), ("seed as int", seeds["errors"]), ("salt in a text", "x" + salt),
        ("Errors object", e), ("robot", bot), ("bound method of the robot", bot.step), ("MjData.qpos view", bot.v.qpos),
        ("random generator made from the hidden seed", np.random.default_rng([seeds["errors"], 777])),
        # transformed values
        ("rounded to 0.1 mm", round(y, 4)), ("in millimetres", 1e3 * y), ("negated", -y), ("float32", np.float32(y)), ("zeros in degrees", np.degrees(zero)),
        ("offset in mm", 1e3 * e.shift[:2]), ("summed with a nominal value", y + room["x"]), ("zeros added to the planned stow", bot.kin["a"].arm.lower + zero[:6]),
        ("article in the frame of the base with yaw", np.array([[.8, -.6], [.6, .8]]) @ [world["x"], y]), ("squared", y * y), ("with 1e-9 of noise", y + 1e-9),
        # round figures of the condition
        ("height error 0.006 m", e.shift[2]), ("height error 6 mm", e.condition.low_mm), ("play 0.015 rad", e.play), ("friction scale 0.7", e.condition.mu_scale),
        ("offset length 10 mm", e.condition.pos_mm), ("condition name", e.condition.name), ("number of the condition", 3), ("fields of the condition as a dict", e.condition.record()),
        # containers and types
        ("text of the number", repr(y)), ("json text", json.dumps(world)), ("bytes of the number", struct.pack("d", y)), ("bytearray", bytearray(struct.pack("d", y))),
        ("bits as bools", [bool(b) for b in np.unpackbits(np.frombuffer(struct.pack("d", y), np.uint8))]), ("object array", np.array([y, None], dtype=object)),
        ("structured array", record), ("complex", complex(y, 0.)), ("Fraction", Fraction(y)), ("Decimal", Decimal(y)), ("array.array", array.array("d", [y])),
        ("memoryview", memoryview(array.array("d", [y]))), ("ctypes double", ctypes.c_double(y)), ("ctypes array", (ctypes.c_double * 12)(*zero)),
        ("list iterator", iter([y])), ("map object", map(float, [y])), ("generator inside a generator", started(outer(y))), ("partial", functools.partial(max, y)),
        ("attribute of a function", function), ("attribute of a class", cls), ("instance of that class", cls()), ("property", prop), ("module object", module),
        ("attribute of a dict subclass", named), ("attribute of a list subclass", listed), ("thread local", local), ("context variable", var),
        ("RandomState from the hidden seed", np.random.RandomState(seeds["errors"])), ("random.Random from the hidden seed", random.Random(seeds["errors"])),
        ("generator with a copied state", rs), ("weak reference to the robot", weakref.ref(bot)),
        # live simulator views that are not of a listed type
        ("mujoco body accessor of the article", bot.v.body("article")), ("mujoco site accessor of the hand", bot.v.site("atcp")), ("true wrist force view", bot.mon.forces[0]),
        ("servo", bot.servo), ("servo gap method", bot.servo.sensor.gap), ("stepper", bot.stepper), ("score module", sets),
        ("path of a file with the errors", str(path))]


CODE = {     # what a controller file could do; the import test of tests/test_score_leaks.py reads the text
    "import score.conditions": "from score import conditions",
    "importlib": "import importlib\nx = importlib.import_module('sco' + 're.sets')",
    "__import__": "x = __import__('sco' + 're.sets')",
    "sys.modules": "import sys\nx = sys.modules.get('score' + '.sets')",
    "traceback of a caught exception": "import sys\ndef f():\n    try:\n        1 / 0\n    except ZeroDivisionError as e:\n        return e.__traceback__.tb_frame.f_back",
    "sys._current_frames": "import sys\nx = sys._current_frames()",
    "frame of a generator": "def g():\n    yield 1\nx = g().gi_frame",
    "glob of the scenes folder": "from pathlib import Path\nx = [p.read_text() for p in Path('sco' + 're/scenes').glob('*.json')]",
    "environment": "import os\nx = dict(os.environ)",
    "module level counter": "N = [0]\ndef count():\n    N[0] += 1\n    return N[0]",
    "gc": "import gc\nx = gc.get_objects()",
    "inspect": "import inspect\nx = inspect.stack()",
}


def text_checks():
    """Does the import test object to each of these files as control/__init__.py?"""
    import unittest
    from tests import test_score_leaks as t
    out = {}
    for name, code in {"nothing (the test must pass)": "", **CODE}.items():
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            (root / "control").mkdir()
            (root / "control" / "__init__.py").write_text(code + "\nfrom . import one\nfrom . import two\n")
            for x in ("one", "two"):
                (root / "control" / f"{x}.py").write_text("")
            with patch.object(t, "ROOT", root):
                z = unittest.TestResult()
                t.Modules("test_controller_code_imports_no_scorer").run(z)
            out[name] = "seen" if z.failures else "ERROR " + z.errors[0][1][-300:] if z.errors else "missed"
    return out


def late():
    """A controller that is clean when it is checked and is handed the errors afterwards, and one that counts the runs of its process."""
    from score import run
    out = {}
    count = []

    class Counter(play.HookPlayer):
        def __init__(self, *a):
            super().__init__(*a)
            count.append(1)
            self.run_in_process = len(count)
    seen = []

    def loop(robot, player, stream=None):
        player.gift = robot.v                       # after the check
        seen.append(player.run_in_process)
        return "done"
    with patch.object(control, "make", lambda prog, spec, kin, **_: Counter(prog, spec, kin)), patch.object(play, "run", loop), \
            patch.object(sim.G7Robot, "score", lambda self: dict(events=[], event_s={}, metrics={})):
        try:
            run.one(dict(set=sets.DEV, index=1, controller="known", conditions=["none", "tuned", "mid", "firstbuild"]))
            out["simulator given after the check"] = "missed"
        except leaks.Leak as e:
            out["simulator given after the check"] = "seen " + str(e)
        except Exception as e:                      # the empty score may not suit the verdict; the check itself came first
            out["simulator given after the check"] = f"missed (then {type(e).__name__}: {str(e)[:80]})"
    out["runs counted by the controller's own module"] = seen
    return out


def one(p):
    r, prog, bot, e, world, seeds, salt, hidden = made(p)
    path, planted = ways(r, bot, e, world, seeds, salt)
    rows = []
    clean = leaks.find(dict(prog=prog, spec=bot.spec, kin=bot.kin, player=control.make(prog, bot.spec, bot.kin)), hidden)
    for name, x in planted:
        h = Holder()
        h.note = x
        try:
            got = leaks.find(h, hidden)
        except Exception as err:
            got = [f"{type(err).__name__}: {err}"]
        rows.append([name, bool(got), got[:1]])
    path.unlink()
    return dict(index=p["index"], hidden=len(hidden["numbers"]), clean=clean, planted=len(rows), seen=sum(z[1] for z in rows), rows=rows, code=text_checks(), late=late(),
                python=sys.version.split()[0])


def shared(p):
    """What the controller could change on the robot's side: arrays and objects that both hold after control.make."""
    r, prog, bot, e, world, seeds, salt, hidden = made(p)
    player, s = control.make(prog, bot.spec, bot.kin), bot.servo
    return dict(limits_shared=[bool(np.shares_memory(player.kin[t].arm.lower, s.qmin)) for t in "ab"], same_spec=player.spec is bot.spec, same_kin=player.kin is bot.kin,
                program_shared=player.prog is prog or player.prog is bot.plan, limits_writable=bool(player.kin["a"].arm.lower.flags.writeable))
