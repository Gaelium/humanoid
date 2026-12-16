"""Small dynamic control. Uniform transverse motion of free material sections.

The measured 3D tips move independently of the reduced cloth reaction.
The extension loads only on use. All private binaries stay under .local.
"""
import ctypes as ct
from dataclasses import dataclass
from functools import lru_cache
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

import numpy as np

from .material_sites import contact_sites, face_area

ROOT = Path(__file__).resolve().parents[1]
SOURCE = Path(__file__).with_name("strip.cpp")
COMPILER = shutil.which(os.environ.get("CXX", "c++"))
FLAGS = ("-std=c++17", "-O2", "-ffp-contract=off", "-fPIC", "-shared")
DT = .00025
DOUBLE = ct.c_double
POINTER = ct.POINTER(DOUBLE)
SCALARS = ("h rho elastic tau_axial tau_bend kn support zeta face_mu floor_mu "
           "radius skin span plane gravity").split()
ARRAYS = ("mass", "width", "bend", "sites")
STATUS = ("ok", "element", "nose", "speed", "backend")


class Model(ct.Structure):
    _fields_ = ([(name, ct.c_int) for name in ("n", "count", "sub")]
                + [(name, DOUBLE) for name in SCALARS]+[(name, POINTER) for name in ARRAYS])


@lru_cache(maxsize=1)
def backend():
    if not COMPILER:
        raise RuntimeError("A local C++17 compiler is required")
    version = subprocess.check_output([COMPILER, "--version"])
    key = hashlib.sha256(SOURCE.read_bytes()+version+repr(FLAGS).encode()).hexdigest()
    path = ROOT/".local/cxcloth"/f"strip_{key[:20]}.so"
    if not path.exists():
        path.parent.mkdir(exist_ok=True, parents=True)
        with tempfile.TemporaryDirectory(dir=path.parent) as tmp:
            obj = Path(tmp)/"strip.so"
            subprocess.run([COMPILER, *FLAGS, str(SOURCE), "-o", str(obj)], check=True,
                           env=dict(os.environ, TMPDIR=tmp))
            os.link(obj, path)
    lib = ct.CDLL(str(path))
    lib.cx_strip.argtypes = [ct.POINTER(Model), ct.c_int, ct.c_int, *([POINTER]*5)]
    lib.cx_strip.restype = ct.c_int
    lib.cx_strip_energy.argtypes = [ct.POINTER(Model), POINTER, POINTER]
    lib.cx_strip_energy.restype = DOUBLE
    return lib, dict(compiler=version.decode().splitlines()[0], flags=list(FLAGS),
                     library_sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def buffer(a):
    return a.ctypes.data_as(POINTER)


def checked(a, shape):
    a = np.array(a, dtype=np.float64, order="C", copy=True)
    if a.shape != shape or not np.isfinite(a).all():
        raise ValueError("Unexpected native input")
    return a


@dataclass
class State:
    tick: int
    sections: np.ndarray
    history: np.ndarray


@dataclass
class Block:
    state: State
    observations: np.ndarray
    frames: np.ndarray


class Strip:
    """Single dry article. Contact and geometric inputs use SI units."""
    def __init__(self, sheet, c, mass, rule, sub, radius):
        if (not 1 <= sub <= 240 or sub != int(sub) or radius not in (.002, .008)
                or c["order"] != 2 or c["dt"] != DT or mass <= 0.):
            raise ValueError("Unexpected strip setup")
        xyz = sheet.vertices
        levels, maps = np.unique(xyz[:, 0], return_inverse=True)
        h = float(levels[1]-levels[0])
        n = len(levels)
        if n < 3 or not np.allclose(np.diff(levels), h, rtol=1.e-10, atol=1.e-12):
            raise ValueError("Require a uniform longitudinal material grid")
        columns = maps[sheet.triangles]
        if np.any(np.ptp(columns, axis=1) != 1) or np.ptp(xyz[:, 2]) > 1.e-12:
            raise ValueError("Every face must join adjacent transverse sections on the rest chart")
        rho = mass/sheet.area
        width = np.bincount(columns.min(axis=1), face_area(xyz[sheet.triangles]))/h
        bend = c["bend"]*np.array([np.ptp(xyz[maps == i, 1]) for i in range(n)])/h
        stations = mass*np.bincount(maps, sheet.mass_fraction)
        integration = contact_sites(sheet, rule)
        material = integration.points(xyz)
        u = material[:, 0]-levels[0]
        order = np.argsort(u, kind="stable")
        index = np.clip(np.floor(u/h).astype(int), 0, n-2)
        t = np.clip(u/h-index, 0., 1.)
        sites = np.column_stack([u, material[:, 1], integration.area, index, t])[order]
        arrays = (checked(stations, (n,)), checked(width, (n-1,)), checked(bend, (n,)),
                  checked(sites, (len(u), 5)))
        if (any(np.min(a) <= 0. for a in arrays[:3]) or (sites[:, 2] <= 0.).any()
                or len(u) < 1 or len(u) > 1_000_000):
            raise ValueError("Invalid material data")
        values = (h, rho, c["modulus"]/(1.-c.get("nu", .25)**2), c.get("membrane_time", .000004),
                  c.get("bend_time", .00005), c["stiffness"], c["stiffness"]/3., c["damping"],
                  c["face_mu"], c["layer_mu"], radius, .002, .032, .007, 9.81)
        if not np.all(np.isfinite(values)) or min(values) <= 0.:
            raise ValueError("Use positive finite material coefficients")
        self._arrays = arrays  # Keep native coefficient buffers alive for every call.
        self.m = Model(n, len(u), sub, *values, *(buffer(a) for a in arrays))
        self.cell = maps
        self.rule = rule
        self.digest = hashlib.sha256(b"".join(a.astype("<f8").tobytes() for a in arrays)
                                    +np.asarray(values, dtype="<f8").tobytes()).hexdigest()

    def rest(self):
        m = self.m
        state = np.zeros((m.n, 5))
        state[:, 0] = m.h*np.arange(m.n)
        state[:, 1] = m.plane-m.gravity*m.rho/m.support
        return State(0, state, np.zeros((2, m.count, 4)))

    def energy(self, sections):
        s = checked(sections, (self.m.n, 5))
        force = np.empty((self.m.n, 2))
        u = backend()[0].cx_strip_energy(ct.byref(self.m), buffer(s), buffer(force))
        if not np.isfinite(u) or not np.isfinite(force).all():
            raise ValueError("Invalid strip state")
        return u, force

    def advance(self, state, poses):
        m = self.m
        count = len(poses)
        if (not isinstance(state.tick, int) or state.tick < 0 or count < 1
                or state.tick+count > 1_000_000 or state.tick % 20):
            raise ValueError("Invalid exchange interval")
        data = checked(poses, (count, 2, 5, 3))
        if (not np.allclose(np.linalg.norm(data[:, :, 1:3], axis=-1), 1., atol=1.e-9, rtol=0.)
                or np.max(np.linalg.norm(data[:, :, 4], axis=-1))*DT > .01
                or np.max(np.linalg.norm(data[:, :, 3], axis=-1))*DT > .0005):
            raise ValueError("Invalid rigid motion")
        sections = checked(state.sections, (m.n, 5))
        history = checked(state.history, (2, m.count, 4))
        obs = np.empty((count, 24))
        frames = np.empty(((count+19)//20, m.n, 5))
        status = backend()[0].cx_strip(ct.byref(m), state.tick, count, buffer(data), buffer(sections),
                                      buffer(history), buffer(obs), buffer(frames))
        if status:
            raise ArithmeticError(STATUS[status])
        if (not all(np.isfinite(z).all() for z in (sections, history, obs, frames))
                or np.any(np.diff(sections[:, 0]) <= 0.)):
            raise ArithmeticError("Invalid state after integration")
        return Block(State(state.tick+count, sections, history), obs, frames)


def sparse(state, sub):
    """Only memory from the immediately preceding substep can be reused."""
    where = np.nonzero(state.history[:, :, 3] == state.tick*sub)
    return dict(tick=np.int64(state.tick), sections=state.sections,
                active=np.stack(where, axis=1), memory=state.history[where][:, :3])


def restore(strip, arrays):
    m = strip.m
    tick = int(arrays["tick"])
    active = np.asarray(arrays["active"])
    if (active.ndim != 2 or active.shape[1] != 2 or active.dtype.kind not in "iu"
            or np.any(active < 0) or np.any(active[:, 0] >= 2) or np.any(active[:, 1] >= m.count)
            or len(np.unique(active, axis=0)) != len(active) or not 0 < tick <= 1_000_000):
        raise ValueError("Invalid active site index")
    hist = np.zeros((2, m.count, 4))
    hist[tuple(active.T)] = np.column_stack([checked(arrays["memory"], (len(active), 3)),
                                             np.full(len(active), tick*m.sub)])
    return State(tick, checked(arrays["sections"], (m.n, 5)), hist)
