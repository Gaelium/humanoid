"""CPU static solver with a single-threaded, optional C++17/Eigen backend.

The native library is built only on explicit use. It takes no paths,
reads SI arrays and writes to separate private result buffers.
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
from scipy import sparse


HERE = Path(__file__).resolve().parent
EIGEN = Path(os.environ.get("EIGEN3_INCLUDE_DIR", "/usr/include/eigen3")).resolve()
CXX = shutil.which(os.environ.get("CXX", "c++"))
AVAILABLE = bool(CXX and (EIGEN/"Eigen/SparseCholesky").is_file())
INT, REAL = ct.c_int, ct.c_double
IP, DP = ct.POINTER(INT), ct.POINTER(REAL)
FLAGS = ("-std=c++17", "-O2", "-DNDEBUG", "-DEIGEN_DONT_PARALLELIZE", "-fPIC", "-shared")


class _Input(ct.Structure):
    _fields_ = [
        ("n", INT), ("nt", INT), ("nh", INT),
        ("free_id", IP), ("tri", IP), ("hinge", IP), ("row", IP), ("col", IP),
        ("mass", DP), ("area", DP), ("derivative", DP), ("stiffness", DP),
        ("c11", REAL), ("c22", REAL), ("c12", REAL), ("shear", REAL),
    ]


@lru_cache(maxsize=1)
def backend():
    if not AVAILABLE:
        raise RuntimeError("Set CXX and EIGEN3_INCLUDE_DIR for C++17 and Eigen 3 headers")
    src = HERE/"equilibrium.cpp"
    key = hashlib.sha256(src.read_bytes())
    key.update(subprocess.check_output([CXX, "--version"]))
    key.update((EIGEN/"Eigen/src/Core/util/Macros.h").read_bytes())
    key.update(repr(FLAGS).encode())
    folder = HERE.parent/".local/cxcloth"
    folder.mkdir(parents=True, exist_ok=True)
    path = folder/f"equilibrium_{key.hexdigest()[:20]}.so"
    if not path.exists():
        with tempfile.TemporaryDirectory(dir=folder) as tmp:
            out = Path(tmp)/"equilibrium.so"
            subprocess.run([CXX, *FLAGS, "-I", str(EIGEN), str(src), "-o", str(out)],
                           check=True, env=dict(os.environ, TMPDIR=tmp))
            os.replace(out, path)
    lib = ct.CDLL(str(path))
    lib.cx_probe.argtypes = [ct.POINTER(_Input), DP, DP, DP, DP, DP]
    lib.cx_probe.restype = INT
    lib.cx_settle.argtypes = [ct.POINTER(_Input), DP, INT, REAL, REAL, REAL, DP, IP]
    lib.cx_settle.restype = INT
    return lib


def _pointer(array):
    return array.ctypes.data_as(DP)


def _prepare(sheet, xyz, fabric, stiffness, c12):
    x = np.array(xyz, dtype=np.float64, order="C", copy=True)
    n, nt, nh = len(sheet.uv), len(sheet.tri), len(sheet.hinge)
    free = ~sheet.held
    if (x.shape != (n, 3) or not np.isfinite(x).all() or free.shape != (n,) or free.dtype != bool
            or not free.any() or sheet.lumped.shape != (n,) or sheet.area.shape != (nt,)
            or sheet.derivative.shape != (nt, 3, 2) or sheet.tri.shape != (nt, 3)
            or sheet.hinge.shape != (nh, 4)):
        raise ValueError("Invalid mesh, coordinates or fixed vertices")
    for ids in (sheet.tri, sheet.hinge):
        if ids.dtype.kind not in "iu" or np.any(ids < 0) or np.any(ids >= n):
            raise ValueError("Vertex outside the array")
    k = sparse.csr_matrix(stiffness, dtype=np.float64, copy=True)
    k.check_format(full_check=True)
    if k.shape != (nh, nh):
        raise ValueError("Need an angle stiffness matrix")
    k.sum_duplicates()
    asym = k-k.T
    if np.max(np.abs(asym.data), initial=0.) > 1e-12*np.max(np.abs(k.data), initial=0.):
        raise ValueError("Asymmetric bending stiffness")
    k = ((k+k.T)*.5).tocsr()
    k.eliminate_zeros()
    if np.any((k.diagonal() <= 0.) & (np.diff(k.indptr) > 0)):
        raise ValueError("Nonpositive active hinge stiffness")
    if max(3*n, 3*nt, 4*nh, 16*k.nnz) >= 2**31:
        raise ValueError("Mesh exceeds the native index range")
    c11, c22 = fabric.tensile
    if (min(c11, c22, fabric.shear, fabric.density) <= 0 or c12*c12 >= c11*c22
            or not np.isfinite([c11, c22, fabric.shear, fabric.density, c12]).all()):
        raise ValueError("Nonphysical material")
    free_id = np.where(free, np.cumsum(free)-1, -1)
    integers = [np.ascontiguousarray(a, dtype=np.int32) for a in
                (free_id, sheet.tri, sheet.hinge, k.indptr, k.indices)]
    reals = [np.ascontiguousarray(a, dtype=np.float64) for a in
             (sheet.lumped*fabric.density, sheet.area, sheet.derivative, k.data)]
    if (any(not np.isfinite(a).all() for a in reals)
            or np.min(reals[0]) <= 0. or np.min(reals[1]) <= 0.):
        raise ValueError("Invalid geometry or coefficients")
    model = _Input(n, nt, nh, *(a.ctypes.data_as(IP) for a in integers),
                   *(_pointer(a) for a in reals), c11, c22, c12, fabric.shear)
    model.buffers = integers + reals  # Keep all borrowed storage alive through the C call.
    return model, x, free


def probe(sheet, xyz, fabric, stiffness, direction, c12=0.):
    """Energy, gradient, Hessian times direction in free-node order."""
    model, x, free = _prepare(sheet, xyz, fabric, stiffness, c12)
    v = np.ascontiguousarray(direction, dtype=np.float64)
    if v.shape != (int(free.sum()), 3) or not np.isfinite(v).all():
        raise ValueError("Need a perturbation per free node")
    e = REAL()
    gradient, product = np.empty_like(v), np.empty_like(v)
    rc = backend().cx_probe(ct.byref(model), _pointer(x), _pointer(v), ct.byref(e),
                            _pointer(gradient), _pointer(product))
    if rc != 0:
        raise RuntimeError(f"Static derivative probe failed with status {rc}")
    return e.value, gradient, product


@dataclass(frozen=True)
class Result:
    status: str
    xyz: np.ndarray
    trace: np.ndarray


def solve(sheet, xyz, fabric, stiffness, *, tolerance=.005, limit=300,
          shift=4e4, max_step=.005, c12=0.):
    """Minimize total potential. Each trace row starts at the indicated state.

    Columns are potential J, max force/mass, regularizer, line-search scale,
    max accepted movement m, actual/predicted decrease, LDLT count, halvings.
    The last row describes termination with no movement.
    """
    if (not isinstance(limit, int) or not 0 <= limit <= 10000 or tolerance <= 0.
            or shift < 0. or max_step <= 0. or not np.isfinite([tolerance, shift, max_step]).all()):
        raise ValueError("Invalid solve parameters")
    model, x, _ = _prepare(sheet, xyz, fabric, stiffness, c12)
    trace = np.zeros((limit+1, 8))
    used = INT()
    rc = backend().cx_settle(ct.byref(model), _pointer(x), limit, tolerance, shift, max_step,
                             _pointer(trace), ct.byref(used))
    names = {0: "stable", 1: "iteration_limit", 2: "no_descent", 3: "not_positive_definite",
             -2: "invalid_state", -1: "native_error"}
    return Result(names[rc], x, trace[:used.value])
