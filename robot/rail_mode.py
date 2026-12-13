"""Scoped MuJoCo collision experiment for a single, serial CPU worker."""
import ctypes as ct
import fcntl
from contextlib import contextmanager
from functools import lru_cache
from pathlib import Path
import subprocess
import threading

import mujoco as mj
from .ledger import ROOT,digest,hash_file

_lock=threading.Lock()


@lru_cache(None)
def module():
    if mj.mj_version()!=4001000:
        raise RuntimeError("The rail-only experiment needs the pinned MuJoCo 4.1.0 runtime")
    folder=Path(mj.__file__).resolve().parent
    header=folder/"include"
    library=folder/"libmujoco.so.4.1.0"
    source=Path(__file__).resolve().parents[1]/"native/rail.cpp"
    flags=["-std=c++17","-Wall","-Wextra","-Werror","-fPIC","-O2","-shared"]
    version=subprocess.check_output(["g++","--version"])
    key=digest(version+str(flags).encode()+source.read_bytes()+hash_file(library).encode())
    directory=ROOT/".local/native"
    directory.mkdir(exist_ok=True,parents=True)
    target=directory/(key+".so")
    with (directory/"compile.lock").open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        if not target.exists():
            tmp=target.with_suffix(".temp.so")
            subprocess.run(["g++",*flags,"-I",str(header),str(source),str(library),"-o",str(tmp)],
                           check=True)
            tmp.replace(target)
    lib=ct.CDLL(str(target))
    lib.rail_install.argtypes=[ct.c_void_p]
    lib.rail_restore.argtypes=[ct.POINTER(ct.c_int)]
    lib.rail_install.restype=lib.rail_restore.restype=ct.c_int
    return lib,key


@contextmanager
def scope(m):
    """Restore the worker-local table even when a trajectory aborts."""
    if threading.current_thread() is not threading.main_thread() or not _lock.acquire(False):
        raise RuntimeError("A single serial model may use the rail table")
    try:
        if not isinstance(m,mj.MjModel):
            raise TypeError("Expected a MuJoCo model")
        lib,key=module()
        calls=(ct.c_int*2)()
        info=dict(rail_backend=key)
        status=lib.rail_install(m._address)
        if status:
            raise ValueError(f"Unsupported rail model or version ({status})")
        try:
            yield info
        finally:
            if lib.rail_restore(calls):
                raise RuntimeError("Unexpected collision table change")
            info["rail_calls"]=list(calls)
    finally:
        _lock.release()
