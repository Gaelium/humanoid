"""A canonical digest of everything that can be reached from an object, for the invariance test: if two controllers built in
worlds with different hidden errors have the same digest, no transformation of an error is stored in them."""
import ctypes
import hashlib
import struct
from types import BuiltinFunctionType, CodeType, FunctionType, GeneratorType, MethodType, ModuleType

import numpy as np

PLAIN = (int, float, complex, str, bytes, bytearray, np.generic)


class State:
    """bases=False leaves out the array behind a view, which a deep copy does not keep."""
    def __init__(self, x, bases=True):
        self.bases = bases
        self.h, self.seen, self.keep = hashlib.sha256(), {}, []
        self.types, self.opaque, self.outside, self.numbers = {}, set(), set(), []
        self.walk(x, "")
        self.digest = self.h.hexdigest()

    def put(self, *parts):
        for p in parts:
            self.h.update((p if isinstance(p, bytes) else str(p).encode()) + b"\0")

    def walk(self, x, path):
        if x is None or isinstance(x, bool):
            return self.put("const", x)
        if isinstance(x, ModuleType):
            self.outside.add("module " + x.__name__)
            return self.put("module", x.__name__)
        if isinstance(x, type):
            self.outside.add("class " + x.__module__ + "." + x.__qualname__)
            return self.put("class", x.__qualname__)
        if isinstance(x, PLAIN):
            if isinstance(x, (int, float, np.integer, np.floating)):
                self.numbers.append((path, float(x)))
            return self.put(type(x).__name__, struct.pack("d", x) if isinstance(x, float) else repr(x))
        if id(x) in self.seen:
            return self.put("again", self.seen[id(x)])
        self.seen[id(x)] = len(self.seen)
        self.keep.append(x)
        name = type(x).__module__ + "." + type(x).__qualname__
        self.types[name] = self.types.get(name, 0) + 1
        self.put("object", name)
        if isinstance(x, np.ndarray):
            self.put(x.shape, x.dtype.str)
            if x.dtype.kind == "O":
                for i, v in enumerate(x.ravel()):
                    self.walk(v, f"{path}[{i}]")
            else:
                self.put(x.tobytes())
                if x.dtype.kind in "iuf":
                    self.numbers += [(path, float(v)) for v in x.ravel()]
            return None if x.base is None or not self.bases else self.walk(x.base, path + ".base")
        if isinstance(x, (np.random.Generator, np.random.RandomState)):
            bits = x.bit_generator if isinstance(x, np.random.Generator) else x
            return self.put(repr(bits.state if isinstance(x, np.random.Generator) else x.get_state()))
        parts = []
        if isinstance(x, dict) or type(x).__name__ == "mappingproxy":
            for i, (k, v) in enumerate(x.items()):
                self.walk(k, f"{path} key")
                self.walk(v, f"{path}[{k!r}]")
        elif isinstance(x, (list, tuple, set, frozenset)) or type(x).__name__ == "deque":
            parts += list(enumerate(sorted(x, key=repr) if isinstance(x, (set, frozenset)) else x))
        elif isinstance(x, FunctionType):
            self.outside.add("globals of " + x.__module__)
            parts += [("closure", [c.cell_contents for c in x.__closure__ or ()]), ("defaults", x.__defaults__), ("kw", x.__kwdefaults__)]
        elif isinstance(x, MethodType):
            parts += [("self", x.__self__), ("func", x.__func__)]
        elif isinstance(x, GeneratorType):
            parts += list(x.gi_frame.f_locals.items()) if x.gi_frame else []
            parts += [("from", x.gi_yieldfrom)]
        elif isinstance(x, (BuiltinFunctionType, CodeType)):
            return self.put(repr(getattr(x, "__qualname__", x)))
        elif not hasattr(x, "__dict__") and not any("__slots__" in t.__dict__ for t in type(x).__mro__) or isinstance(x, ctypes._SimpleCData):
            self.opaque.add(f"{path}: {name}")
        parts += list(getattr(x, "__dict__", {}).items())
        for t in type(x).__mro__:
            s = t.__dict__.get("__slots__", ())
            parts += [(n, getattr(x, n)) for n in ((s,) if isinstance(s, str) else s) if n not in ("__dict__", "__weakref__") and hasattr(x, n)]
        for n, v in parts:
            self.put(n)
            self.walk(v, f"{path}.{n}")


def flat(c):
    """Every bit of a command."""
    return b"".join([struct.pack("d", c.t), c.q["a"].tobytes(), c.q["b"].tobytes(), c.phase.encode(), struct.pack("2d", *c.base),
                     *(struct.pack("2d", g.open_m, -1. if g.force_N is None else g.force_N) for _, g in sorted(c.jaw.items()))])
