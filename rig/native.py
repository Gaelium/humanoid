"""Opens the libraries that native/build.sh makes from rig/kernel.c and rig/planner.c."""
import ctypes as ct
from functools import lru_cache
import hashlib
from pathlib import Path

import mujoco as mj

ROOT = Path(__file__).resolve().parents[1]


def opened(name):
    """The build of rig/<name>.c that is on disk now -> (library, MuJoCo library, None) or (None, None, reason).
    A build or an edit during the life of the process counts at the next call."""
    built, text = ROOT / ".local/native" / mj.__version__ / f"{name}.so", ROOT / "rig" / f"{name}.c"
    if not built.exists():
        return None, None, f"rig/{name}.c is not built, run native/build.sh"
    return _open(name, *((str(p), p.stat().st_ino, p.stat().st_mtime_ns) for p in (built, text)))


@lru_cache(None)
def _open(name, built, text):
    try:
        lib = ct.CDLL(built[0])
        physics = ct.CDLL(str(next(Path(mj.__path__[0]).glob("libmujoco*"))))   # the copy the bindings already loaded
    except (OSError, StopIteration) as error:
        return None, None, f"rig/{name}.c does not load: {error}"
    lib.source.restype = ct.c_char_p
    want = hashlib.sha256(Path(text[0]).read_bytes()).hexdigest().encode()
    if lib.source() == want:
        return lib, physics, None
    if want in Path(built[0]).read_bytes():         # the loader keeps the first library that it opened under a name
        return None, None, f"an older build of rig/{name}.c is loaded, start a new process"
    return None, None, f"the build is older than rig/{name}.c, run native/build.sh"
