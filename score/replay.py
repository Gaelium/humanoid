"""Did a controller's commands follow from its program and its readings, and from nothing else?

Every scored run is recorded (``Tape``): what the controller was given, every reading, every command. After the last run of
a job one fresh Python process gets all of that except the commands and drives a new controller with the same readings, the
runs in reverse order. Its commands must be the same bits. In that process score and simq do not exist, the environment is
empty, and no file outside the packages a controller may import can be opened. So a controller that peeked at the simulator, the errors, the clock, a file or
an earlier run gives other commands here, or none.

From check_leaks/alone.py of the separate audit (int-check2). It costs about a second per run.
"""
import inspect
import os
from pathlib import Path
import pickle
import struct
import subprocess
import sys
import tempfile

import numpy as np

from .leaks import Leak

ROOT = Path(__file__).resolve().parents[1]
OPEN = ("control", "rig", "fable", "robot", "bodies", "hardware", "scripts")    # all the repository that a controller may import


def flat(c):
    """Every bit of a command."""
    x, speed = c.base or (np.nan, np.nan)
    return b"".join([struct.pack("<3d", c.t, x, speed), *(np.asarray(c.q[k], dtype="<f8").tobytes() for k in sorted(c.q)), c.phase.encode(),
                     *(struct.pack("<2d", g.open_m, np.nan if g.force_N is None else g.force_N) for _, g in sorted(c.jaw.items()))])


class Tape:
    """Stands between the loop and the controller, and passes everything on unchanged."""

    def __init__(self, name, given, player):
        """``given``: pickled (program, spec, kinematics, options), from before the controller was made."""
        self.name, self.given, self.player = name, given, player
        self.readings, self.commands = [], []

    def step(self, reading):
        self.readings.append(pickle.dumps(reading, 5))      # before the controller can change it
        c = self.player.step(reading)
        if c is not None:
            self.commands.append(flat(c))
        return c


CHILD = r'''
import os, pickle, sys
folder, body, hand = sys.argv[1:]
sys.path.insert(0, folder)
real = os.path.realpath
code = tuple(real(p) + os.sep for p in (sys.prefix, sys.base_prefix, os.path.dirname(os.__file__), *(os.path.join(folder, x) for x in os.listdir(folder))))

class Closed:
    def find_spec(self, name, path=None, target=None):
        if name.split(".")[0] in ("score", "simq", "tests", "plant"):
            raise ImportError(name + " is closed to a controller")
sys.meta_path.insert(0, Closed())
import bodies, contextlib, control, struct
import numpy as np
jobs = pickle.load(open(os.path.join(folder, "in.pickle"), "rb"))
using = getattr(bodies, "using", None)
FLAT
out, watching = open(os.path.join(folder, "out.pickle"), "wb"), False

def audit(event, args):
    if watching and event == "open" and isinstance(args[0], (str, bytes)):
        name = os.fsdecode(args[0])
        if not real(name).startswith(code):
            raise PermissionError("a controller opened " + name)
sys.addaudithook(audit)
with using(body, hand) if using else contextlib.nullcontext():
    for given, readings in jobs:
        commands, why = [], None
        prog, spec, kin, options = pickle.loads(given)
        watching = True
        try:
            player = control.make(prog, spec, kin, **options)
            for x in readings:
                c = player.step(pickle.loads(x))
                if c is None:
                    break
                commands.append(flat(c))
        except Exception as e:
            why = type(e).__name__ + ": " + str(e)
        watching = False
        pickle.dump((commands, why), out)
out.close()
'''


def check(tapes, body="outboard155", hand="broad", timeout=300.):
    """Raises Leak at the first command that a controller of its own would not have sent."""
    if not tapes:
        return
    tapes = tapes[::-1]
    with tempfile.TemporaryDirectory() as d:
        for name in OPEN:
            os.symlink(ROOT / name, Path(d) / name)
        (Path(d) / "in.pickle").write_bytes(pickle.dumps([(x.given, x.readings) for x in tapes], 5))
        child = subprocess.run([sys.executable, "-I", "-B", "-c", CHILD.replace("FLAT", inspect.getsource(flat)), d, body, hand], cwd=d, capture_output=True, text=True, timeout=timeout,
                               env=dict(HOME=d, TMPDIR=d, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1"))
        if child.returncode:
            raise Leak("The controller does not run on its own: " + child.stderr.strip()[-600:])
        with open(Path(d) / "out.pickle", "rb") as f:
            answers = [pickle.load(f) for _ in tapes]
    for x, (commands, why) in zip(tapes, answers):
        if commands == x.commands:
            continue
        n = next((i for i, (a, b) in enumerate(zip(x.commands, commands)) if a != b), min(len(x.commands), len(commands)))
        raise Leak(f"On the readings of run {x.name} alone the controller sends another command {n} of {len(x.commands)}"
                   + (f" ({why})" if why else ""))
