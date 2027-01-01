"""The third form of sight in the loop: candidate 8 with it, beside the stored runs of candidate 8. Simulated, camera controller, used requests only. Every job is a study.

    python -m study22.lists jobs built                 4 jobs
    python -m study22.lists jobs gate [find|check]     90 jobs, 45 for each half
    entry study22.loop:one, --track pkg3 --priority 25 --timeout 7200

One job is the stored one of candidate 8 for that request with the two settings second and sent of sight, under all six conditions. study18/record.py goes round the run: it keeps the looks, and the true offsets in the record.
Beside that stands for every run a file with all commands and readings of its joints every 20 ms (paths), which the controller had itself: where the play of a joint lay can be read from it without another run.
"""
import json
from unittest.mock import patch

import numpy as np

from plant import candidate8
from plant.trial7 import merged
from simq import store

from . import lists

ARM = merged(candidate8.ARMS["r8"], dict(options=dict(sight=dict(second=True, sent=True))))
BUILT = ("fresh7", 43), ("fresh7", 23), ("fresh7", 106), ("homesthree", 160)       # of lists.BUILT, so that no more than 100 jobs are needed in all
EVERY = 4               # ticks


def job(k, why, arm=ARM):
    return json.loads(json.dumps(dict(set=k[0], index=k[1], controller="camera", conditions=lists.SIX, contacts="all", entry="score.run:one", keep=dict(robot="simple", arm="third", stored=None, why=why), **arm)))


def jobs(group, half=None):
    if group == "built":
        return [job(k, "built") for k in BUILT]
    out = []
    for name, some in lists.groups().items():
        halves = lists.halves(some)
        out += [job(k, f"{name} {halves[k]}") for k in halves if half in (None, halves[k])]
    return out


def home():
    from study18 import record
    return record.HOME.with_name("study22-looks") if record.HOME.name == "study18-looks" else record.HOME.parent.parent / "study22-looks" / "try"


def one(p):
    from study18 import record
    import control
    again, keep, paths = record.again, record.keep, {}

    def spied(x):
        """The second controller that study18/record.py plays the finished run to, with a look at what goes in and out"""
        rows, make, inside = [], control.make, []

        def made(*given, **more):
            inside.append(0)
            try:
                ctl = make(*given, **more)
            finally:
                inside.pop()
            if inside:                                      # make calls itself for the parts that stand around a controller
                return ctl
            step = ctl.step

            def logged(r):
                c = step(r)
                if c is not None and len(rows) % EVERY == 0:
                    rows.append((c.phase, r.t, *c.q["a"], *c.q["b"], *r.q["a"], *r.q["b"], *(c.jaw[k].open_m for k in "ab"), *(r.jaw[k] for k in "ab"), *(r.wrist_N[k] or 0. for k in "ab")))
                elif c is not None:
                    rows.append(None)
                return c
            return Spied(ctl, logged)
        with patch.object(control, "make", made):
            out = again(x)
        paths[x.name] = [z for z in rows if z]
        return out

    def kept(whole, x, notes):
        out, rows = keep(whole, x, notes), paths.pop(x.name)
        names = list(dict.fromkeys(z[0] for z in rows))
        file = home() / "paths" / f"{out['run']}.npz"
        file.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(file, names=np.array(names), phase=np.array([names.index(z[0]) for z in rows], dtype=np.int16), rows=np.array([z[1:] for z in rows], dtype=np.float32))
        return out
    with patch.object(record, "HOME", home()), patch.object(record, "again", spied), patch.object(record, "keep", kept):
        return record.one(p)


class Spied:
    def __init__(self, ctl, step):
        self.ctl, self.step = ctl, step

    def __getattr__(self, name):
        return getattr(self.ctl, name)
