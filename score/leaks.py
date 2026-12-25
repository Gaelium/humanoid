"""Finds what a planner may not have left in a program and a robot may not have left in its spec, before a controller gets them.

Planner and controller run in a closed process (score/closed.py) and get arguments only. What is handed over there is the
planned program with its notes, settings and feedback hooks, the robot spec, the kinematics and the options. Two checks run on
it before every scored run, and either fails the job.

``check``  searches for values: a hidden seed, an injected error, a value of the true room, the salt. Also for facts that are the
           same in all conditions, which a comparison cannot see: the zero errors before they are scaled, the direction of the
           offset, a seed plus or minus up to 1000, the seed of the request, the salt backwards, turned round or with every
           character moved by up to 3. It sees exact values, in numbers and in texts, not rounded ones.
``same``   compares with what is handed over in a world with other hidden errors (conditions.DECOY): equal bit for bit, or
           something depends on them. That also finds a secret that was rounded, converted or combined with something else.

Both see what ``Trace`` sees: attributes, containers, arrays, dtypes, closures, defaults, docstrings, annotations, class
attributes, caches. It refuses modules, open iterators, paths of files and every type it cannot look into.
"""
from collections import OrderedDict, deque
import dataclasses
import functools
import gc
from itertools import zip_longest
import marshal
import os
from pathlib import Path
import re
import struct
import sys
from types import (BuiltinFunctionType, FunctionType, GeneratorType, GenericAlias, GetSetDescriptorType, MappingProxyType, MemberDescriptorType,
                   MethodType, ModuleType, SimpleNamespace, UnionType)

import numpy as np

NEAR = 1e-12
WINDOW = 1000                   # a number this close to a seed is not there by chance
GRAM = 8                        # characters of the salt in a row that give it away
ROOT = Path(__file__).resolve().parents[1]
BOXES = (dict, list, tuple, set, frozenset, deque, OrderedDict, MappingProxyType)
PLAIN = (int, float, complex, str, bytes, bytearray, np.generic)
SKIP = ("__dict__", "__weakref__", "_abc_impl", "__module__", "__qualname__")
NUMBER = re.compile(r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?")


class Leak(RuntimeError):
    pass


@functools.lru_cache(None)
def _ours(module):
    """Is this a module of this repository, not of Python or of a library?"""
    top = module.split(".")[0]
    return (ROOT / top).is_dir() or (ROOT / f"{top}.py").exists()


def _known(t):
    """Can everything that an object of type t holds be read? True for classes written here on top of plain ones."""
    return all(k in (object, SimpleNamespace, *BOXES) or k.__module__ in ("abc", "typing", "dataclasses") or k.__flags__ & 1 << 9 and _ours(k.__module__)
               for k in t.__mro__)


def _slots(t):
    s = t.__dict__.get("__slots__", ())
    return [n for n in ((s,) if isinstance(s, str) else s) if n not in ("__dict__", "__weakref__")]


def _cells(f):
    for c in f.__closure__ or ():
        try:
            yield c.cell_contents
        except ValueError:                              # not filled yet
            yield None


class Trace:
    """Everything that can be reached from x, always in the same order. ``items``: (path, content) to compare. ``values``: (path,
    number, text or array) to search. Raises Leak at anything a controller has no business holding, or that cannot be read."""

    def __init__(self, x):
        self.items, self.values, self.seen, self.keep = [], [], {}, []
        self.walk(x, "")

    def refuse(self, path, what):
        raise Leak(f"The controller would hold {what} at {path}")

    def dtype(self, d, path):
        """-> what to compare. A dtype can carry a dictionary that no printout shows."""
        for i, sub in enumerate([d, *([d.subdtype[0]] if d.subdtype else []), *(f[0] for f in (d.fields or {}).values())]):
            if sub.metadata:
                self.walk(sub.metadata, f"{path}.dtype {i}.metadata")
        return d.str if d.names is None else repr(d)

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
            if isinstance(x, np.generic):
                put(self.dtype(x.dtype, path))
            self.values.append((path, x))
            return put(t.__name__, struct.pack("d", x) if t is float else x.tobytes() if isinstance(x, np.generic) else repr(x))
        if id(x) in self.seen:
            return put("again", self.seen[id(x)])
        self.seen[id(x)] = len(self.seen)
        self.keep.append(x)                             # so that its id is not used again
        put(t.__module__, t.__qualname__)
        parts = []
        if isinstance(x, type):
            put(x.__module__, x.__qualname__)
            if _ours(x.__module__):                     # what a class carries is state as well: attributes, text, annotations
                parts = [*((k, v) for k, v in vars(x).items() if k not in SKIP), ("bases", x.__bases__)]
        elif t is np.ndarray:
            put(x.shape, self.dtype(x.dtype, path), None if x.dtype.hasobject else x.tobytes())
            self.values.append((path, x))
            parts = list(enumerate(x.ravel())) if x.dtype.kind == "O" else self.refuse(path, "objects in an array") if x.dtype.hasobject else []
            parts += [(n, x[n]) for n in x.dtype.names or ()]
            parts += [("base", x.base)] if x.base is not None else []
        elif isinstance(x, np.dtype):
            put(self.dtype(x, path))
        elif t is np.random.Generator:                  # a random stream gives away the seed it was made from
            bits = x.bit_generator
            put(repr(bits.state))
            parts = [("seed", getattr(getattr(bits, "seed_seq", None) or getattr(bits, "_seed_seq", None), "entropy", None))]
        elif t is FunctionType:
            put(x.__module__, x.__qualname__, marshal.dumps(x.__code__, 2))     # 2: without references, which vary
            home = sys.modules.get(x.__globals__.get("__name__"))
            parts = [("closure", list(_cells(x))), ("defaults", x.__defaults__), ("kw", x.__kwdefaults__), ("dict", x.__dict__),
                     ("doc", x.__doc__), ("annotations", x.__annotations__), ("consts", x.__code__.co_consts)]
            parts += [("globals", x.__globals__)] if home is None or x.__globals__ is not vars(home) else []
        elif t is type(Trace.walk.__code__):
            put(marshal.dumps(x, 2))
            parts = [("consts", x.co_consts)]
        elif t is MethodType:
            parts = [("self", x.__self__), ("func", x.__func__)]
        elif t is BuiltinFunctionType:
            put(x.__qualname__)
            parts = [] if x.__self__ is None or isinstance(x.__self__, ModuleType) else [("self", x.__self__)]
        elif t is functools.partial:
            parts = [("func", x.func), ("args", x.args), ("kw", x.keywords), ("dict", x.__dict__)]
        elif t is GeneratorType:
            put(x.gi_code.co_name, x.gi_frame and x.gi_frame.f_lasti)
            parts = [*(x.gi_frame.f_locals.items() if x.gi_frame else ()), ("from", x.gi_yieldfrom)]
        elif t in (staticmethod, classmethod):
            parts = [("func", x.__func__), ("dict", x.__dict__)]
        elif t is property:
            parts = [("get", x.fget), ("set", x.fset), ("del", x.fdel), ("doc", x.__doc__)]
        elif t is functools.cached_property:
            parts = [("func", x.func), ("doc", x.__doc__)]
        elif t is functools._lru_cache_wrapper:
            held = gc.get_referents(x)                  # the cache is among them, and with a size limit links that hide the results
            if any(type(y).__name__ == "_lru_list_elem" for y in held):
                self.refuse(path, "a cache with results that cannot be read")
            parts = [("func", x.__wrapped__), ("dict", x.__dict__), ("cache", [y for y in held if type(y) is dict and y is not x.__dict__]), ("doc", x.__doc__)]
        elif t in (GenericAlias, UnionType) or t.__module__ == "typing":
            put(repr(x))
            self.values.append((path, repr(x)))
        elif t in (np.ufunc, MemberDescriptorType, GetSetDescriptorType):
            put(x.__name__)
        elif t is type(Ellipsis) or t is type(NotImplemented):
            pass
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


def _numbers(x):
    return [float(v) for _, v in Trace(x).values if isinstance(v, (int, float, np.integer, np.floating))]


def _grams(salt):
    out = set()
    for text in (salt, salt[::-1]):
        for shift in range(-3, 4):
            s = "".join(chr(ord(c) + shift) for c in text.lower())
            out.update((s + s)[i:i + GRAM] for i in range(len(s)))
    return out


def secrets(errors, seeds, salt, room, world, believed=None, request=None):
    """What is hidden in one run. ``believed``: what the controller was told; the rest of the true room is hidden too."""
    told = _numbers(room if believed is None else believed)
    hidden = [errors.angle, *errors.shift[:2], *errors.zero, *_numbers(world), *(_numbers(room) if believed is not None else ())]
    hidden = [x for x in hidden if min((abs(x - y) for y in told), default=1.) > NEAR]
    a, unit = errors.angle, errors.unit                 # the same in all conditions
    facts = np.array([a, a - np.pi, a - 2 * np.pi, a / (2 * np.pi), np.degrees(a), np.cos(a), np.sin(a), *unit, *(.5 * (unit + 1.)), *np.degrees(unit)])
    hidden = np.array([*hidden, *facts, *-facts])
    hidden = np.concatenate([hidden, hidden.astype(np.float32)])
    # Whole numbers and round figures (0, .5, a default of the category) are not evidence of a leak. An offset that points almost along an
    # axis has the cosine 1 in single precision: that was a false alarm on request 11 of dev150.
    hidden = hidden[np.round(hidden, 3) != hidden]
    seeds = sorted({float(errors.seed), *map(float, seeds), *([float(request["seed"])] if request else [])})
    return dict(numbers=np.unique(np.concatenate([hidden, seeds])), seeds=np.array([s for s in seeds if s > 100 * WINDOW]),
                text=_grams(salt))


def _closest(sorted_, a):
    i = np.searchsorted(sorted_, a)
    n = len(sorted_)
    return np.minimum(np.abs(sorted_[np.minimum(i, n - 1)] - a), np.abs(sorted_[np.maximum(i - 1, 0)] - a)) if n else np.full(np.shape(a), np.inf)


def find(x, hidden):
    """-> [where a hidden value stands]. ``x``: a Trace, or anything one can be made of."""
    out = []
    for path, v in (x if isinstance(x, Trace) else Trace(x)).values:
        if isinstance(v, (str, bytes, bytearray)):
            text = (v if isinstance(v, str) else v.decode("latin1")).lower()
            if any(text[i:i + GRAM] in hidden["text"] for i in range(len(text) - GRAM + 1)):
                out.append(f"{path}: the salt")
            v = np.array([float(z) for z in NUMBER.findall(text)])
        a = np.asarray(v)
        if a.dtype.kind == "O":                         # a whole number of more than 64 bits
            a = np.array([float(v)]) if isinstance(v, int) and v.bit_length() < 1000 else np.empty(0)
        if a.dtype.kind == "c":
            a = np.stack([a.real, a.imag])
        if a.dtype.kind in "iuf" and a.size:
            a = a.astype(float).ravel()
            a = a[np.isfinite(a)]
            hit = (_closest(hidden["numbers"], a) <= NEAR) | (_closest(hidden["seeds"], a) <= WINDOW)
            if hit.any():
                out.append(f"{path}: hidden value {a[hit][0]!r}")
    return out


def check(given, hidden):
    """``given``: a dictionary of what is handed over, or its Trace."""
    found = find(given, hidden)
    if found:
        raise Leak("The controller would get " + "; ".join(found[:6]))


def camera(calibration, nominal, image):
    """What a camera hands to a planner: its nominal calibration, with nothing tied to it, and a plain picture."""
    known = {k: getattr(nominal, k) for k in ("axes", "rays") if k in vars(calibration)}        # what a calibration works out and keeps
    wanted = {**{k: v for k, v in vars(nominal).items() if k not in ("axes", "rays")}, **known}
    if type(calibration) is not type(nominal) or [(k, c) for k, c in Trace(vars(calibration)).items if k] != [(k, c) for k, c in Trace(wanted).items if k]:
        raise Leak("The planner would get a calibration that is not the nominal one")
    if type(image) is not np.ndarray or image.dtype != np.uint16 or image.dtype.metadata:
        raise Leak("The planner would get something that is no plain picture")


def borrowed(believed, room):
    """Raises Leak when the room that a planner worked out from pictures holds an exact number of the true one. Round figures are defaults."""
    true = np.unique([x for x in _numbers(room) if round(x, 3) != x])
    out = [f"{path}: {v!r}" for path, v in Trace(believed).values if isinstance(v, (float, np.floating)) and round(float(v), 3) != v and len(true) and _closest(true, float(v)) <= NEAR]
    if out:
        raise Leak("The planner knows exact numbers of the true room: " + "; ".join(out[:6]))


def same(given, decoy):
    """``given`` and what is given in a world with other hidden errors, as Trace each, must be equal."""
    for a, b in zip_longest(given.items, decoy.items):
        if a != b:
            raise Leak(f"What the controller would get at {(a or b)[0]} depends on the hidden errors")
