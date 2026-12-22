"""Finds what a controller must not have, by walking everything it can reach from its inputs.

``check`` runs before every scored trial. It fails the job when a hidden seed, an injected error, a value of the true
room or a simulator object can be reached from the controller, its program, its robot spec or its kinematics:
through attributes, containers, arrays, plan notes, ``prog.c``, feedback hooks and closures. It compares values, so it
does not see a secret that was first combined with something else; tests/test_score_leaks.py covers that by replaying
a controller on recorded readings, and by listing what the controller's modules import.
"""
from types import BuiltinFunctionType, FunctionType, MethodType, ModuleType

import numpy as np

FORBIDDEN = ("MjModel", "MjData", "G7Robot", "Monitor", "Task", "Errors", "Condition", "Observer", "World", "JointInstrumented",
             "Sensors", "LegacyPlayer")
NEAR = 1e-12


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
