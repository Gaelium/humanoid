"""The closed process, seen from inside. score/closed.py starts this file as a script and says what it is for.

It loads numpy and MuJoCo, asks the kernel to shut the file system (Landlock), and then forks once for every plan, run and
replay. Each fork installs ``guard`` before the first line of planner or controller code is imported, serves one conversation
and ends. What it prints is thrown away, and a refusal goes to the scorer at once, on the pipe that carries the answers and that no
fork can read. So nothing of one run is left for the next, and nothing of the scorer is in its memory.

``guard`` is a Python audit hook. It refuses by default: an event passes only when it is in FREE or meets a rule below. A
refusal raises in the code that tried, and the scorer then fails the job, caught or not. ``hide`` is for os.stat and its relatives,
and ``alone`` for what one process may set for another; both raise no event. What all this is worth stands in score/closed.py.
"""
import ctypes
import io
import operator
import os
import pathlib
import pickle
import struct
import sys

import numpy as np

# Events that move nothing in or out of the process.
FREE = frozenset("""builtins.id compile exec marshal.loads code.__new__ object.__getattr__ object.__setattr__ object.__delattr__ sys._getframe
sys.excepthook sys.unraisablehook pickle.find_class array.__new__ ctypes.addressof ctypes.cdata ctypes.cdata/buffer pathlib.Path.glob""".split())
SHUT = ("score", "simq", "tests", "plant", "cxbench", "fable.holdout", "_posixshmem", "_ctypes_test", "_testcapi")   # imports
CODE = (".py", ".pyc", ".c", ".h", ".so")       # what may be read below a project folder, besides
DATA = ("/rig/reference.json",)
HOME = ("/rig/", "/bodies/", "/hardware/")      # all files of these: models of bodies and hands, checks of the compiled planner
NEVER = ("/..", "/evidence/", "/results/", "/scenes/", "/holdout")
TOLD = "!"                                      # the letter of a refusal, which comes before the next answer
ARM = []                                        # fable.kin.Arm. Package 6 puts a function under that name while another body is installed


def guard(libraries, project, tell, on=None):
    """The audit hook. ``libraries``: folders in which every file may be read. ``project``: folders of which only code may be.
    ``tell``: gets the text of every refusal. ``on``: a list that switches it, or None for a hook that nobody can switch off.
    Everything it needs is held here, so that code which patches os or os.path changes nothing."""
    libraries, project = tuple(libraries), tuple(project)
    starts, ends, main, library, folders = str.startswith, str.endswith, ctypes.pythonapi._handle, ctypes.CDLL, tuple(x.rstrip("/") for x in (*libraries, *project))
    free, shut, code, data, home, never, reads = FREE, SHUT, CODE, DATA, HOME, NEVER, os.O_WRONLY | os.O_RDWR | os.O_CREAT | os.O_TRUNC | os.O_APPEND

    def readable(path):
        if isinstance(path, bytes):
            path = path.decode("utf8", "replace")
        if not isinstance(path, str):
            return False
        path = "".join(path)                    # an ordinary text, whatever its class says about itself
        if "/../" in path or ends(path, "/.."):
            return False
        if starts(path, libraries) or path in folders:
            return True                         # to open a folder like a file fails by itself; the search for modules tries it
        return starts(path, project) and not any(x in path for x in never) and (ends(path, (*code, *data)) or any(x in path for x in home))

    def allowed(event, args):
        if event == "import":
            name = "".join(args[0])
            return not any(name == x or starts(name, x + ".") for x in shut)
        if event == "open":
            path, mode, flags = args
            return readable(path) and (mode in ("r", "rb") if mode is not None else not flags & reads)
        if event in ("os.listdir", "os.scandir"):
            path = args[0]
            return type(path) is str and "/.." not in path and (path in folders or starts(path, libraries) or starts(path, project))
        if event == "ctypes.dlopen":
            return type(args[0]) is str and ".so" in args[0] and "/.." not in args[0] and starts(args[0], (*libraries, *project))
        if event == "ctypes.dlsym":
            return type(args[0]) is library and args[0]._handle != main and starts(args[0]._name, (*libraries, *project))
        return False

    def hook(event, args):
        if event in free or on == [] or allowed(event, args):
            return
        text = f"{event} {', '.join(repr(x)[:150] for x in args[:2])}"
        tell(text)
        raise (ImportError if event == "import" else PermissionError)("closed to planners and controllers: " + text)
    return hook


def hide(libraries, project):
    """os.stat, os.lstat, os.access and os.readlink raise no audit event. From here on what is closed looks to them as if it were not
    there, and so to os.path.exists, isfile, getsize, realpath and pathlib. That is no refusal and is not reported: the standard library
    looks around by itself while it is imported. The search for modules has its own way and is not touched."""
    folders = tuple(x.rstrip("/") for x in (*libraries, *project))

    def there(path):
        path = os.fspath(path)
        path = path.decode("utf8", "replace") if isinstance(path, bytes) else path
        path = path if path.startswith("/") else project[0] + path          # the working folder
        return "/.." not in path and (path in folders or path.startswith(tuple(libraries)) or path.startswith(tuple(project)) and not any(x in path for x in NEVER)
                                      or any(x.startswith(path.rstrip("/") + "/") for x in folders))     # and the folders above
    for name in ("stat", "lstat", "access", "readlink"):
        def asked(path, *more, plain=getattr(os, name), blind=name == "access", **kw):
            if isinstance(path, int) or there(path):
                return plain(path, *more, **kw)
            if blind:
                return False
            raise FileNotFoundError(2, "closed to planners and controllers", path)
        setattr(os, name, asked)
    own = getattr(pathlib, "_NormalAccessor", None)     # Python 3.10 keeps the functions here
    if own:
        own.stat, own.readlink = staticmethod(os.stat), staticmethod(os.readlink)


def alone(tell):
    """The kernel lets a process set the processors, the scheduling and the priority of another one of the same user, and that would last: the process
    from which all runs are forked would carry a note from one run to the next. From here on each of these calls works for the caller itself only. A try
    for another process is refused and reported like those of ``guard``."""
    me, one = os.getpid(), os.PRIO_PROCESS

    def refuse(name, args):
        text = f"os.{name} for another process {', '.join(repr(x)[:150] for x in args)}"
        tell(text)
        raise PermissionError("closed to planners and controllers: " + text)

    def shut(name, plain):
        def asked(pid, *more):
            pid = operator.index(pid)           # once: what it says of itself counts here and in the call
            return plain(pid, *more) if pid in (0, me) else refuse(name, (pid, *more))
        return asked

    def ranked(which, who, priority, plain=os.setpriority):
        which, who = operator.index(which), operator.index(who)
        return plain(which, who, priority) if which == one and who in (0, me) else refuse("setpriority", (which, who, priority))
    own = sys.modules.get("posix", os)
    os.setpriority = own.setpriority = ranked
    for name in ("sched_setaffinity", "sched_setscheduler", "sched_setparam"):
        asked = shut(name, getattr(os, name))
        setattr(os, name, asked)
        setattr(own, name, asked)


def landlock(folders):
    """From here on the kernel itself lets this process and its children open and list below ``folders`` and nothing else: no other
    file, no writing, no new names, no programs, and from version 4 on no TCP. Names, sizes, UDP and local sockets are not its
    business. -> version of the kernel interface, 0 where there is none."""
    libc = ctypes.CDLL(None, use_errno=True)
    libc.syscall.restype = ctypes.c_long
    abi = libc.syscall(444, None, ctypes.c_size_t(0), 1)
    if abi < 1:
        return 0
    rights = (1 << {1: 13, 2: 14, 3: 15, 4: 15}.get(abi, 16)) - 1
    rules = struct.pack("<QQ", rights, 3)[:16 if abi >= 4 else 8]
    ruleset = libc.syscall(444, rules, ctypes.c_size_t(len(rules)), 0)
    for folder in folders:
        fd = os.open(folder, os.O_PATH | os.O_CLOEXEC)
        read = 1 << 2 | (1 << 3 if os.path.isdir(folder) else 0)
        if libc.syscall(445, ruleset, 1, struct.pack("<Qi", read, fd), 0):
            raise OSError(ctypes.get_errno(), f"Landlock rule for {folder}")
        os.close(fd)
    if libc.prctl(38, 1, 0, 0, 0) or libc.syscall(446, ruleset, 0):
        raise OSError(ctypes.get_errno(), "Landlock")
    os.close(ruleset)
    return abi


def read(fd):
    """One message: its length, one letter, and the rest. None at the end of the stream."""
    parts, need, head = [], 9, None
    while need:
        x = os.read(fd, need)
        if not x:
            return None
        parts.append(x)
        need -= len(x)
        if not need and head is None:
            head = b"".join(parts)
            parts, need = [], struct.unpack("<Q", head[:8])[0]
    return head[8:].decode("latin1"), b"".join(parts)


def write(fd, kind, data=b""):
    data = memoryview(struct.pack("<Q", len(data)) + kind.encode("latin1") + data)
    while data:
        data = data[os.write(fd, data):]


class Packer(pickle.Pickler):
    """For what holds arms: their class goes by a name of its own, because fable.kin may show another one in its place."""
    def persistent_id(self, x):
        return "arm" if ARM and x is ARM[0] else None


class Unpacker(pickle.Unpickler):
    def persistent_load(self, name):
        return ARM[0]


def pack(x):
    f = io.BytesIO()
    Packer(f, 5).dump(x)
    return f.getvalue()


def unpack(data):
    return Unpacker(io.BytesIO(data)).load()


def flat(c):
    """Every bit of a command of two arms. score/closed.py makes a command of it again."""
    q = [np.asarray(c.q[k], dtype="<f8") for k in "ab"]
    if len(c.q) != 2 or len(c.jaw) != 2 or any(x.shape != (6,) for x in q):
        raise ValueError("A command has six joint goals and one grip for each of the arms a and b")
    jaws = [y for k in "ab" for y in (c.jaw[k].open_m, np.nan if c.jaw[k].force_N is None else c.jaw[k].force_N)]
    return struct.pack("<?7d", c.base is not None, c.t, *(c.base or (0., 0.)), *jaws) + q[0].tobytes() + q[1].tobytes() + c.phase.encode()


def plain(x):
    """What a controller says about itself, as JSON can hold it."""
    if hasattr(x, "tolist"):
        x = x.tolist()
    if isinstance(x, dict):
        return {str(k): plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple, set)):
        return [plain(v) for v in x]
    return x if x is None or isinstance(x, (bool, int, str)) or isinstance(x, float) and x - x == 0. else None if isinstance(x, float) else repr(x)[:200]


def told(error):
    """-> (kind of end, text). A controller that stops says why with rig.api.Stopped."""
    from traceback import walk_tb               # its own texts would open every source file, this one too
    from rig import api
    if isinstance(error, api.Stopped):
        return "S", f"{error.reason}: {error.detail}"
    where = [f"{f.f_code.co_filename}, line {n}, in {f.f_code.co_name}\n" for f, n in walk_tb(error.__traceback__) if f.f_code.co_filename != __file__]
    return "X", "".join(where)[-1200:] + f"{type(error).__name__}: {error}"[:600]


def work(kind, data, get, put):
    """One conversation. Planner and controller code is imported here and nowhere else."""
    import contextlib
    import importlib
    import json
    import time
    from fable import kin
    from rig import planner                     # both before any body or hand is installed
    import bodies
    ARM[:] = [kin.Arm]
    p = pickle.loads(data)
    bodies.settings(p["body"], p["hand"])       # a hand may have to be made known first
    using = getattr(bodies, "using", None)
    with using(p["body"], p["hand"]) if using else contextlib.nullcontext():
        if kind == "P":                         # plan
            module, name = p["at"].split(":")
            t = time.perf_counter()
            out = getattr(importlib.import_module(module), name)(*p["given"], **p["options"])
            seconds = time.perf_counter() - t
            out = out if isinstance(out, tuple) else (out.prog, out.refusal, out.believed, out.info)
            return put("P", pack((*out, seconds)))
        import control
        player = control.make(*unpack(p["given"]), **p["options"])
        if kind == "T":                         # the readings of a finished run, all at once
            sent, why = [], ""
            try:
                for x in p["readings"]:
                    c = player.step(pickle.loads(x))
                    if c is None:
                        break
                    sent.append(flat(c))
            except BaseException as error:
                why = told(error)[1]
            return put("T", json.dumps(dict(sizes=[len(x) for x in sent], why=why)).encode() + b"\n" + b"".join(sent))
        put("M")                                # made; now the run
        while (message := get()) is not None:
            kind, data = message
            if kind == "Q":
                log = getattr(player, "log", None)
                return put("L", json.dumps(plain(log) if isinstance(log, dict) else None).encode())
            c = player.step(pickle.loads(data))
            put(*("N",) if c is None else ("C", flat(c)))


def serve(get, put, libraries, project, message):
    """The life of one fork."""
    import resource
    resource.setrlimit(resource.RLIMIT_NPROC, (0, 0))
    tell = lambda text: put(TOLD, text.encode(errors="replace"))
    sys.addaudithook(guard(libraries, project, tell))
    hide(libraries, project)
    alone(tell)
    try:
        work(*message, get, put)
    except BaseException as error:              # SystemExit as well: a controller that quits has raised
        put(*(lambda kind, text: (kind, text.encode()))(*told(error)))
        while (message := get()) is not None and message[0] != "Q":
            pass


def main():
    folder, libraries, project, preload = pickle.loads(read(0)[1])
    get, put = os.dup(0), os.dup(1)
    nothing = os.open("/dev/null", os.O_RDWR)
    os.dup2(nothing, 0)
    os.dup2(2, 1)
    sys.path.insert(0, folder)
    for name in preload:
        __import__(name)
    libc = ctypes.CDLL(None)
    libc.prctl(1, 9)                            # ends with the scorer
    abi = landlock([x for x in dict.fromkeys(map(os.path.realpath, (folder, *libraries, *project))) if os.path.exists(x)])
    write(put, "K", str(abi).encode())
    while (message := read(get)) is not None:
        if (pid := os.fork()) == 0:
            libc.prctl(1, 9)
            os.dup2(nothing, 1)                 # what a controller prints is no answer, and no other run may find it
            os.dup2(nothing, 2)
            serve(lambda: read(get), lambda *x: write(put, *x), libraries, project, message)
            os._exit(0)
        _, status = os.waitpid(pid, 0)
        if status:
            write(put, "D", (f"signal {status & 127}" if status & 127 else f"exit code {status >> 8}").encode())


if __name__ == "__main__":
    main()
