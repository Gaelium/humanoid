"""Planner and controller run in a process of their own that holds nothing but what they are given.

``Closed`` starts it (score/inside.py) once per job. In it there is no scorer, no simulator state, no true room, no error, no
seed, no condition name and no request number. Its purpose is that an honest planner or controller cannot get at these by accident.
It is no prison for code that wants to get out: against that only reading the code helps.

What holds for code that uses Python as usual
    Files, folders, programs, sockets. An audit hook refuses by default: opening or listing anything but the libraries and the code
        in LINKS, starting a program, every socket (UDP too). A try fails the job, caught or not.
    Names and sizes. To os.stat, os.lstat, os.access and os.readlink, and with them os.path.exists and pathlib, such a file looks as if
        it were not there. That is not reported.
    Environment and arguments are fixed here and carry nothing.
    Earlier runs. Every plan, run and replay is a fork of a process in which no planner or controller code ever ran. What it prints
        goes to /dev/null, and its refusals go straight to the scorer, on a pipe of which no fork has the reading end. Nor can it
        leave a mark on the process it was forked from: os.sched_setaffinity, sched_setscheduler, sched_setparam and setpriority work
        for the caller itself only, and signals and limits for other processes are refused by the hook. A try fails the job. So none can
        read what another left, but for the flags of the shared pipes named below. Two deliberate detours still set the processors of
        the parent, and nothing reports them: importing posix afresh after taking it out of sys.modules, and taking the original function
        out of the closure of the one that stands in its place.
    The way out. A command is a fixed row of numbers and a phase name. A program is unpickled from a short list of classes only,
        with the same hook switched on.
    The clock and draws of its own. The commands of a scored run come from there, one per reading. ``check`` then drives a second
        controller in a new fork with the recorded readings and wants the same bits. A controller that looks at the clock and does not
        let it change a command is not noticed.
What the kernel (Landlock) still refuses when the hook is gone
    Opening, listing and writing files outside the same folders, starting programs, and TCP from version 4 of its interface on. The
    version is in the record (replay.landlock); 0 means that this kernel has none, and then the hook stands alone.
What does not hold
    The hook sees Python and not C: a C function that is called through ctypes passes unseen. It also lives in the process that it
    watches, and code can switch it off in plain Python through the frames above it. Neither is reported. Such code still finds no
    secret in its own process, only what it was given, but it has what the kernel leaves open: UDP and local sockets, memory shared
    between runs, processors and priority of the process that it was forked from, names and sizes of files.
    posix.stat instead of os.stat, os.statvfs, and flags of the two pipes that all forks share (os.set_blocking) are not watched.
    Knowledge in the code itself, a table of errors worked out elsewhere for example, passes every check.
    None of this covers a planner that another entry patches into score/controllers.py. It runs in the scorer's process, under the same
    hook without the os.stat part but beside everything that is hidden, which it can read from the frames. Its runs are marked
    controllers.HERE; score.table prints the mark beside the row and score.table compare refuses them.

LINKS is all the repository that can be imported there. To try another controller, put a folder in its place:

    with unittest.mock.patch.dict(closed.LINKS, control=Path("my_control")): run.one({...})
"""
import contextlib
import io
import json
import os
from pathlib import Path
import pickle
import struct
import subprocess
import sys
import tempfile
import time

import mujoco
import numpy as np

from fable import kin
from rig import api

from . import inside
from .leaks import Leak

ROOT = Path(__file__).resolve().parents[1]
LINKS = {name: ROOT / name for name in ("control", "rig", "fable", "robot", "bodies", "hardware", "scripts", "cx", "cxsense")}
LINKS["controllers.py"] = ROOT / "score/controllers.py"
LIBRARIES = tuple(dict.fromkeys(f"{x}/" for x in (sys.prefix, os.path.dirname(os.__file__), "/usr/lib/x86_64-linux-gnu", "/lib/x86_64-linux-gnu")))
NATIVE = ROOT / ".local/native" / mujoco.__version__
PLAIN = dict(builtins="set frozenset complex bytearray slice range", collections="OrderedDict deque defaultdict", functools="partial", types="SimpleNamespace",
             copyreg="_reconstructor", _codecs="encode", **{"numpy": "ndarray dtype", "numpy.core.multiarray": "_reconstruct scalar", "numpy._core.multiarray": "_reconstruct scalar",
             "numpy.core.numeric": "_frombuffer", "numpy._core.numeric": "_frombuffer", "numpy.random._pickle": "__generator_ctor __bit_generator_ctor",
             "numpy.random._pcg64": "PCG64", "numpy.random.bit_generator": "SeedSequence __pyx_unpickle_SeedSequence"})
_on, _installed = [], []
if not isinstance(kin.Arm, type):
    raise ImportError("Import score before bodies.using installs another body")
inside.ARM[:] = [kin.Arm]


class Broken(Exception):
    """Planner or controller code raised. The text says where."""


class Programs(inside.Unpacker):
    """Reads what a planner sent back. Classes of the linked packages and plain values; no function can be called by name."""
    def find_class(self, module, name):
        if name in PLAIN.get(module, "").split():
            return super().find_class(module, name)
        if module.split(".")[0] in LINKS and "." not in name:
            found = super().find_class(module, name)
            if isinstance(found, type):
                return found
        raise Leak(f"A program may not hold {module}.{name}")


@contextlib.contextmanager
def guarded():
    """The hook of the closed process in this one, for as long as the block lasts. For what must run here: reading a program, and a
    planner that another entry has put in the place of the committed one."""
    told = []
    if not _installed:
        _installed.append(lambda text: _on[-1].append(text))
        folders = [f"{x}/" for x in dict.fromkeys(p.parent for p in LINKS.values() if p.suffix) | dict.fromkeys((*LINKS.values(), NATIVE))]
        sys.addaudithook(inside.guard((*LIBRARIES, *(x for x in sys.path if x.endswith(".zip"))), folders, _installed[0], _on))
    kept, sys.dont_write_bytecode = sys.dont_write_bytecode, True       # a module that is imported here for the first time is not written down
    _on.append(told)
    try:
        yield
    finally:
        _on.pop()
        sys.dont_write_bytecode = kept
        if told:
            raise Leak("A planner tried what is closed to it: " + "; ".join(told[:4]))


def command(x):
    """The rig.api.Command that inside.flat has packed."""
    based, t, at, speed, *jaws = struct.unpack_from("<?7d", x)
    q = np.frombuffer(x, dtype="<f8", count=12, offset=57).astype(float)
    grip = lambda gap, force: api.Grip(gap, None if force != force else force)
    return api.Command(t=t, q=dict(a=q[:6], b=q[6:]), base=(at, speed) if based else None, phase=x[153:].decode(), jaw=dict(a=grip(*jaws[:2]), b=grip(*jaws[2:])))


class Closed:
    """``body``, ``hand``: what bodies.using installs there. ``preload``: libraries that are loaded once for all forks."""

    def __init__(self, body="outboard155", hand="broad", preload=("mujoco",)):
        self.machine, self.preload, self.p, self.kernel, self.told = dict(body=body, hand=hand), preload, None, None, []

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def start(self):
        self.folder = tempfile.TemporaryDirectory()
        d = Path(self.folder.name)
        (d / "in").mkdir()
        for name, target in LINKS.items():
            os.symlink(target, d / "in" / name)
        self.errors = open(d / "errors", "ab+")         # of the process itself, when it cannot start. The forks do not have it
        self.p = subprocess.Popen([sys.executable, "-I", "-B", str(Path(inside.__file__).resolve())], cwd=d / "in", stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=self.errors, env=dict(HOME="/", TMPDIR="/", OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1"))
        project = [f"{d}/in/", *(f"{x.resolve()}" + "/" * x.is_dir() for x in LINKS.values()), f"{NATIVE}/"]
        self.send("?", pickle.dumps((f"{d}/in", (*LIBRARIES, *(x for x in sys.path if x.endswith(".zip"))), project, self.preload)))
        self.kernel = int(self.receive("K")[1])

    def close(self):
        if self.p:
            self.p.kill()
            self.p.communicate()
            self.errors.close()
            self.folder.cleanup()
            self.p = None

    # --- talk ---------------------------------------------------------------------------------
    def send(self, kind, data=b""):
        with contextlib.suppress(BrokenPipeError):      # then the answer says how it ended
            inside.write(self.p.stdin.fileno(), kind, data)

    def receive(self, wanted):
        """The next answer: one of the letters ``wanted``, or D when the fork is gone. Refusals on the way are kept for ``end``."""
        while (got := inside.read(self.p.stdout.fileno())) is not None and got[0] == inside.TOLD:
            self.told.append(got[1].decode(errors="replace"))
        if got is None or got[0] not in wanted + "D":
            self.errors.seek(0)
            raise RuntimeError(f"The closed process answered {got and got[0]}: {self.errors.read()[-1500:].decode(errors='replace')}")
        return got[0], got[1]

    def ask(self, kind, data, wanted):
        if self.p is None:
            self.start()
        self.send(kind, data)
        return self.receive(wanted)

    def end(self, kind=None):
        """After the last answer of a conversation. Raises Leak if anything was refused in it."""
        if kind in ("X", "S"):
            self.send("Q")
        told, self.told = self.told, []
        if kind == "D" or told:
            self.close()                                # the pipe may hold the rest of a message: the next one gets a new process
        if told:
            raise Leak("A planner or controller tried what is closed to it: " + "; ".join(told[:4]))

    # --- what it is for ------------------------------------------------------------------------
    def plan(self, at, given, options):
        """Calls the planner ``at`` ("module:function") -> (program, refusal, believed room, info, seconds)."""
        kind, data = self.ask("P", pickle.dumps(dict(self.machine, at=at, given=given, options=options), 5), "PXS")
        self.end(kind)
        if kind != "P":
            raise Broken(data.decode(errors="replace") or "the process ended")
        with guarded():
            return Programs(io.BytesIO(data)).load()

    def controller(self, name, given, options):
        """``given``: pickled (program, spec, kinematics)."""
        return Player(self, name, given, options)

    def replay(self, x):
        """Commands of a new controller on the readings of the finished run ``x``, and what it raised."""
        kind, data = self.ask("T", pickle.dumps(dict(self.machine, given=x.given, options=x.options, readings=x.readings), 5), "TXS")
        self.end(kind)
        if kind != "T":
            return [], data.decode(errors="replace")
        head, _, data = data.partition(b"\n")
        head, at, out = json.loads(head), 0, []
        for n in head["sizes"]:
            out.append(data[at:at + n])
            at += n
        return out, head["why"]

    def check(self, runs):
        """Raises Leak at the first command that does not follow from the program and the readings alone."""
        for x in runs[::-1]:
            if x.how == "D":                                # it would end this process too. Such a run is a failure already
                continue
            commands, why = self.replay(x)
            if commands == x.commands:
                continue
            n = next((i for i, (a, b) in enumerate(zip(x.commands, commands)) if a != b), min(len(x.commands), len(commands)))
            raise Leak(f"On the readings of run {x.name} alone the controller sends another command {n} of {len(x.commands)}" + (f" ({why[-600:]})" if why else ""))


class Player:
    """The controller of one run, as rig.play.run wants it. It keeps every reading and every command."""

    def __init__(self, box, name, given, options):
        self.box, self.name, self.given, self.options = box, name, given, options
        self.readings, self.commands, self.log, self.how, self.why = [], [], None, None, ""
        self.longest = 0., None                     # s of computing for one command, and which: a real robot would stand still for it
        self.spent, start = 0., time.perf_counter()     # s for all commands together
        kind, data = box.ask("R", pickle.dumps(dict(box.machine, given=given, options=options), 5), "MXS")
        self.making = time.perf_counter() - start       # s until it was ready: its constructor can compute too
        if kind != "M":
            box.end(kind)
            raise Broken(data.decode(errors="replace"))

    def step(self, reading):
        """None at the end: ``how`` is then N (it had finished), S (it stopped and said why), X (it raised) or D (its process ended)."""
        self.readings.append(pickle.dumps(reading, 5))
        start = time.perf_counter()
        kind, data = self.box.ask("r", self.readings[-1], "CNXS")
        self.longest = max(self.longest, (time.perf_counter() - start, len(self.commands)), key=lambda x: x[0])
        self.spent += time.perf_counter() - start
        if kind == "C":
            self.commands.append(data)
            return command(data)
        self.how, self.why = kind, data.decode(errors="replace")
        return None

    def finish(self):
        """Ends the conversation. Call it once, however the run ended."""
        if self.how in (None, "N"):
            kind, data = self.box.ask("Q", b"", "L")
            self.log = json.loads(data) if kind == "L" else None
            return self.box.end(kind)
        return self.box.end(self.how)
