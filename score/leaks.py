"""Finds what a controller must not have, by walking everything it can reach from its inputs.

Two checks run before every scored trial, and either fails the job.

``check``  searches for values: a hidden seed, an injected error, a value of the true room or a simulator object that can
           be reached from the controller, its program, its robot spec or its kinematics through attributes,
           containers, arrays, plan notes, ``prog.c``, feedback hooks and closures. It sees exact values only.
``same``   compares: the same controller is built once more in a world with other hidden errors (conditions.DECOY), and all
           that can be reached must be equal bit for bit. That also finds a secret that was rounded, converted or
           combined with something else. Modules, open iterators, paths of files and types it cannot look into are refused.

Neither looks at what happens later, during a run. score/replay.py does.
"""
from collections import OrderedDict, deque
import functools
from itertools import zip_longest
import marshal
import os
from pathlib import Path
import struct
import sys
from types import (BuiltinFunctionType, FunctionType, GeneratorType, GetSetDescriptorType, MappingProxyType, MemberDescriptorType, MethodType,
                   ModuleType, SimpleNamespace)

import numpy as np

FORBIDDEN = ("MjModel", "MjData", "G7Robot", "Monitor", "Task", "Errors", "Condition", "Observer", "World", "JointInstrumented",
             "Sensors", "LegacyPlayer")
NEAR = 1e-12
ROOT = Path(__file__).resolve().parents[1]
BOXES = (dict, list, tuple, set, frozenset, deque, OrderedDict, MappingProxyType)
PLAIN = (int, float, complex, str, bytes, bytearray, np.generic)


class Leak(RuntimeError):
    pass


def walk(x, path="", seen=None):
    """(path, value) for every number, text, array and foreign object that can be reached from x."""
    seen = {} if seen is None else seen
    if x is None or isinstance(x, (bool, type, ModuleType, BuiltinFunctionType)):
        return
    if isinstance(x, (int, float, complex, str, bytes, np.generic)):
        yield path, x
        return
    if id(x) in seen:
        return
    seen[id(x)] = x                                     # keeps x alive, so that its id is not used again
    if isinstance(x, np.ndarray):
        yield path, x
        if x.base is not None:
            yield from walk(x.base, path + ".base", seen)
        return
    if isinstance(x, dict):
        for k, v in x.items():
            yield from walk(k, f"{path} key", seen)
            yield from walk(v, f"{path}[{k!r}]", seen)
        return
    if isinstance(x, np.random.Generator):              # a random stream gives away the seed it was made from
        bits = x.bit_generator
        entropy = getattr(getattr(bits, "seed_seq", None) or getattr(bits, "_seed_seq", None), "entropy", None)
        yield path, x
        yield from walk(entropy, path + ".seed", seen)
        return
    if isinstance(x, FunctionType):
        parts = [("closure", [c.cell_contents for c in x.__closure__ or ()]), ("defaults", x.__defaults__),
                 ("kwdefaults", x.__kwdefaults__)]
    elif isinstance(x, MethodType):
        parts = [("self", x.__self__), ("func", x.__func__)]
    else:
        yield path, x
        parts = list(getattr(x, "__dict__", {}).items())
        parts += [(n, getattr(x, n)) for t in type(x).__mro__ for n in _slots(t) if hasattr(x, n)]
        if getattr(x, "gi_frame", None) is not None:     # a controller written as a generator
            parts += list(x.gi_frame.f_locals.items())
        if isinstance(x, (list, tuple, set, frozenset)) or type(x).__name__ in ("deque", "mappingproxy"):
            parts += list(x.items()) if hasattr(x, "items") else list(enumerate(x))
    for name, value in parts:
        yield from walk(value, f"{path}.{name}", seen)


def _slots(t):
    s = t.__dict__.get("__slots__", ())
    return [n for n in ((s,) if isinstance(s, str) else s) if n not in ("__dict__", "__weakref__")]


def _numbers(x):
    return [float(v) for _, v in walk(x) if isinstance(v, (int, float, np.integer, np.floating))]


def secrets(errors, seeds, salt, room, world, believed=None):
    """What is hidden in one run. ``believed``: what the controller was told; the rest of the true room is hidden too."""
    told = _numbers(room if believed is None else believed)
    hidden = [errors.angle, *errors.shift[:2], *errors.zero, *_numbers(world), *(_numbers(room) if believed is not None else ())]
    # Whole numbers and round figures (0, .5, a default of the category) are not evidence of a leak.
    hidden = [x for x in hidden if round(x, 3) != x and min((abs(x - y) for y in told), default=1.) > NEAR]
    return dict(numbers=np.array(sorted({*hidden, *map(float, seeds), float(errors.seed)})), text=salt)


def find(x, hidden):
    out = []
    numbers = hidden["numbers"]
    for path, v in walk(x):
        if isinstance(v, (str, bytes)):
            if hidden["text"] in (v if isinstance(v, str) else v.decode("latin1")):
                out.append(f"{path}: the salt")
        elif isinstance(v, (int, float, np.generic, np.ndarray)):
            a = np.asarray(v)
            if a.dtype.kind in "iuf" and a.size:
                a = a.astype(float).ravel()
                i = np.searchsorted(numbers, a - NEAR)
                hit = (i < len(numbers)) & (np.abs(numbers[np.minimum(i, len(numbers) - 1)] - a) <= NEAR)
                if hit.any():
                    out.append(f"{path}: hidden value {a[hit][0]!r}")
        elif type(v).__name__ in FORBIDDEN:
            out.append(f"{path}: {type(v).__name__}")
    return out


def check(given, hidden):
    found = [f"{name}{p}" for name, x in given.items() for p in find(x, hidden)]
    if found:
        raise Leak("The controller can reach " + "; ".join(found[:6]))


@functools.lru_cache(None)
def _ours(module):
    """Is this a module of this repository, not of Python or of a library?"""
    top = module.split(".")[0]
    return (ROOT / top).is_dir() or (ROOT / f"{top}.py").exists()


def _known(t):
    """Can everything that an object of type t holds be read? True for classes written here on top of plain ones."""
    return all(k in (object, SimpleNamespace, *BOXES) or k.__module__ in ("abc", "typing") or k.__flags__ & 1 << 9 and _ours(k.__module__)
               for k in t.__mro__)


class Trace:
    """``items``: (path, content) of everything that can be reached from x, always in the same order. Raises Leak at anything
    a controller has no business holding, or that cannot be read."""

    def __init__(self, x):
        self.items, self.seen, self.keep = [], {}, []
        self.walk(x, "")

    def refuse(self, path, what):
        raise Leak(f"The controller holds {what} at {path}")

    def walk(self, x, path):
        put = lambda *content: self.items.append((path, content))
        if x is None or isinstance(x, bool):
            return put(x)
        t = type(x)
        if isinstance(x, ModuleType):
            self.refuse(path, f"the module {x.__name__}")
        if t in PLAIN or isinstance(x, np.generic):
            if t is str and os.sep in x and os.path.lexists(x):
                self.refuse(path, f"the path of a file, {x}")
            return put(t.__name__, struct.pack("d", x) if t is float else x.tobytes() if isinstance(x, np.generic) else repr(x))
        if id(x) in self.seen:
            return put("again", self.seen[id(x)])
        self.seen[id(x)] = len(self.seen)
        self.keep.append(x)
        put(t.__module__, t.__qualname__)
        parts = []
        if isinstance(x, type):
            put(x.__module__, x.__qualname__)
            if _ours(x.__module__):                         # what a class carries besides its methods is state as well
                parts = [(k, v) for k, v in vars(x).items() if not k.startswith("__") and k != "_abc_impl"]
        elif t is np.ndarray:
            put(x.shape, x.dtype.str if x.dtype.names is None else repr(x.dtype), None if x.dtype.hasobject else x.tobytes())
            parts = list(enumerate(x.ravel())) if x.dtype.kind == "O" else self.refuse(path, "objects in an array") if x.dtype.hasobject else []
            parts += [("base", x.base)] if x.base is not None else []
        elif t is np.random.Generator:
            put(repr(x.bit_generator.state))
        elif t is FunctionType:
            put(x.__module__, x.__qualname__, marshal.dumps(x.__code__, 2))     # 2: without references, which vary
            parts = [("closure", [c.cell_contents for c in x.__closure__ or ()]), ("defaults", x.__defaults__), ("kw", x.__kwdefaults__), ("dict", x.__dict__)]
        elif t is MethodType:
            parts = [("self", x.__self__), ("func", x.__func__)]
        elif t is BuiltinFunctionType:
            put(x.__qualname__)
            parts = [] if x.__self__ is None or isinstance(x.__self__, ModuleType) else [("self", x.__self__)]
        elif t is functools.partial:
            parts = [("func", x.func), ("args", x.args), ("kw", x.keywords), ("dict", x.__dict__)]
        elif t is GeneratorType:                            # a controller written as a generator
            put(x.gi_code.co_name, x.gi_frame and x.gi_frame.f_lasti)
            parts = [*(x.gi_frame.f_locals.items() if x.gi_frame else ()), ("from", x.gi_yieldfrom)]
        elif t in (staticmethod, classmethod):
            parts = [("func", x.__func__)]
        elif t is property:
            parts = [("get", x.fget), ("set", x.fset)]
        elif t is functools._lru_cache_wrapper:
            parts = [("func", x.__wrapped__)]
        elif t in (np.ufunc, MemberDescriptorType, GetSetDescriptorType):
            put(x.__name__)
        elif t in BOXES or _known(t):
            if isinstance(x, (dict, MappingProxyType)):
                for i, (k, v) in enumerate(x.items()):
                    self.walk(k, f"{path} key {i}")
                    self.walk(v, f"{path}[{k!r}]")
            elif isinstance(x, BOXES):
                parts = list(enumerate(sorted(x, key=repr) if isinstance(x, (set, frozenset)) else x))
            parts += list(getattr(x, "__dict__", {}).items())
            parts += [(n, getattr(x, n)) for k in t.__mro__ for n in _slots(k) if hasattr(x, n)]
            parts += [("type", t)] if t not in (*BOXES, SimpleNamespace) else []
        else:
            self.refuse(path, f"a {t.__module__}.{t.__qualname__}, which the check cannot look into,")
        for name, value in parts:
            self.walk(value, f"{path}.{name}")


def same(given, decoy):
    """``given`` and what was given in a world with other hidden errors, as Trace each, must be equal."""
    for a, b in zip_longest(given.items, decoy.items):
        if a != b:
            raise Leak(f"What the controller holds at {(a or b)[0]} depends on the hidden errors")


def modules():
    """{module: Trace} of what the controller's own modules keep between two runs: values, class attributes, closures."""
    out = {}
    for name, m in list(sys.modules.items()):
        if name in ("rig.play", "rig.api") or name.split(".")[0] == "control":
            own = {k: v for k, v in vars(m).items() if not k.startswith("__") and not isinstance(v, ModuleType)}
            out[name] = Trace({k: v for k, v in own.items() if getattr(v, "__module__", name) == name})
    return out


def unchanged(before, after):
    for name in before.keys() & after.keys():
        for a, b in zip_longest(before[name].items, after[name].items):
            if a != b:
                raise Leak(f"The controller's module {name} keeps something from one run to the next, at {(a or b)[0]}")
