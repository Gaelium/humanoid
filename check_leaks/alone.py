"""The controller alone in a fresh interpreter: only control, rig, fable and robot can be imported, the environment is empty, and it gets
the program, the spec, the kinematics and the recorded readings of a firstbuild run through a pickle. Same commands = nothing else was used.

    python -m simq smoke --entry check_leaks.alone:one --params '{"indices": [31, 33, 21]}'
"""
import hashlib
import os
from pathlib import Path
import pickle
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
CHILD = r'''
import hashlib, os, pickle, struct, sys, time
sys.path.insert(0, sys.argv[1])
opened = []
sys.addaudithook(lambda e, a: opened.append(str(a[0])) if e == "open" and not str(a[0]).endswith((".py", ".pyc", ".so")) else None)
data = open(sys.argv[2], "rb").read()
prog, spec, kin, options, readings = pickle.loads(data)
import control
opened.clear()
player, h, n, t = control.make(prog, spec, kin, **options), hashlib.sha256(), 0, time.perf_counter()
for x in readings:
    c = player.step(x)
    if c is None:
        break
    n += 1
    h.update(b"".join([struct.pack("d", c.t), c.q["a"].tobytes(), c.q["b"].tobytes(), c.phase.encode(), struct.pack("2d", *c.base),
                       *(struct.pack("2d", g.open_m, -1. if g.force_N is None else g.force_N) for _, g in sorted(c.jaw.items()))]))
print(n, h.hexdigest(), round(time.perf_counter() - t, 2), "score" in sys.modules, sorted({m.split(".")[0] for m in sys.modules} & {"score", "simq", "cxsense", "bodies"}),
      sorted(set(opened))[:5], len(os.environ))
'''


def one(p):
    from score import run, sets
    from .state import flat
    from .trace import Recorder
    out = []
    for i in p["indices"]:
        rec = Recorder()
        patches, _ = rec.patches()
        try:
            for x in patches:
                x.start()
            z, = run.one(dict(set=sets.DEV, index=i, controller=p.get("controller", "known"), conditions=["firstbuild"]))["runs"]
        finally:
            for x in reversed(patches):
                x.stop()
        r, kept = rec.runs[0], rec.made[0]["kept"]
        h = hashlib.sha256(b"".join(flat(c) for c in r["commands"])).hexdigest()
        with tempfile.TemporaryDirectory() as d:
            for name in ("control", "rig", "fable", "robot"):
                os.symlink(ROOT / name, Path(d) / name)
            (Path(d) / "in.pickle").write_bytes(pickle.dumps((*kept, r["readings"])))
            t = time.perf_counter()
            child = subprocess.run([sys.executable, "-s", "-B", "-c", CHILD, d, str(Path(d) / "in.pickle")], cwd=d, env=dict(HOME=d, OMP_NUM_THREADS="1"),
                                   capture_output=True, text=True)
        said = child.stdout.split(maxsplit=2)
        out.append(dict(index=i, task=z["request"]["task"], cell=z["request"]["cell"], stepper=z["stepper"], ended=z["metrics"].get("ended"), commands=len(r["commands"]), sha=h[:16],
                        alone=[said[0], said[1][:16], said[2].strip()] if said else child.stderr[-800:], same=bool(said) and said[1] == h and int(said[0]) == len(r["commands"]),
                        child_s=round(time.perf_counter() - t, 1)))
    return out
