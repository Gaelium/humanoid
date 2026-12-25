"""Does the guard (control/guard.py) stop runs that go well, and what does it save in runs that hit something?

one      entry for simq: a job of score.run:one that keeps, per run, every command and every reading as rows of numbers in $SIMQ_OUT, and with them the program as the
         controller got it. ``steps``: [[side, first x, last x, top], ...], boxes that stand on a side return of the true room, 42 mm thick like it. The planner knows of
         them what its picture shows, and nothing says that they are there
play     python -m plant.guard play BATCH [...] [--guard '{...}']: gives a controller with the guard the kept readings of every run of those batches and says when it stops.
         Until a stop its commands are those of the run, so the readings are too: this answers "does it stop, and when" exactly, without physics. What the arm does after
         a stop only a run with the guard can show
hits     python -m plant.guard hits BEFORE AFTER: force and time of every forbidden contact, without and with it

Everything here is simulated. A run that the guard stops is a failure in every score, whatever it saved.
The made-up steps repeat an idea of the separate check of 24 December 2026 (check_plant_four/stepup.py on int-check4c); written anew.
"""
import argparse
import contextlib
import json
import os
from pathlib import Path
import pickle
from unittest.mock import patch
import zlib

import numpy as np

from rig import api
from robot import home_room
from score import closed, inside, run, sets

READ = ("t", "age", "fresh", *(f"q{k}" for k in range(12)), *(f"load{k}" for k in range(12)), *(f"jaw{k}" for k in "ab"), *(f"jaw_load{k}" for k in "ab"), *(f"wrist{k}" for k in "ab"), "x", "yaw")
SENT = ("t", *(f"q{k}" for k in range(12)), *(f"open{k}" for k in "ab"), *(f"force{k}" for k in "ab"), "x", "speed")


def row(r):
    """A reading of two arms as numbers, in the order of READ."""
    two = lambda x: [float(x[k]) for k in "ab"]
    return [r.t, r.age, r.fresh, *r.q["a"], *r.q["b"], *r.load["a"], *r.load["b"], *two(r.jaw), *two(r.jaw_load), *two(r.wrist_N), *r.base]


def reading(x):
    """The rig.api.Reading of such a row. Every number is the one that the controller got."""
    two = lambda n: dict(a=float(x[n]), b=float(x[n + 1]))
    arms = lambda n: dict(a=np.array(x[n:n + 6]), b=np.array(x[n + 6:n + 12]))
    return api.Reading(t=float(x[0]), age=float(x[1]), fresh=bool(x[2]), q=arms(3), load=arms(15), jaw=two(27), jaw_load=two(29), wrist_N=two(31), base=(float(x[33]), float(x[34])))


def sent(data):
    """A command as numbers, in the order of SENT, and its phase."""
    c = closed.command(data)
    force = [np.nan if c.jaw[k].force_N is None else c.jaw[k].force_N for k in "ab"]
    return [c.t, *c.q["a"], *c.q["b"], *(c.jaw[k].open_m for k in "ab"), *force, *(c.base or (np.nan, np.nan))], c.phase


def keep(player, folder):
    """player: score.closed.Player after its run."""
    rows, phases = zip(*map(sent, player.commands))
    names = list(dict.fromkeys(phases))
    np.savez_compressed(folder / f"{player.name}.npz", read=np.array([row(pickle.loads(x)) for x in player.readings], float), sent=np.array(rows, float),
                        phase=np.array([names.index(p) for p in phases], np.int16), names=np.array(names))
    (folder / f"{player.name}.given").write_bytes(zlib.compress(pickle.dumps(dict(given=player.given, options=player.options))))


def stepped(d, plain=home_room.room):
    """robot.home_room.room with the boxes of d["steps"]."""
    more = ""
    for n, (sign, a, b, top) in enumerate(d.get("steps", ())):
        low = 1.09 if sign == d["skirt"] else d["other_return"]
        more += home_room.block(f"step{n}", ((a + b) / 2, sign * .5 * d["aisle"], (low + top) / 2), ((b - a) / 2, .021, (top - low) / 2), home_room.BERRY)
    return plain(d) + more


@contextlib.contextmanager
def built(steps):
    """The true room of every request has these boxes while this lasts."""
    if not steps:
        yield
        return
    request = sets.request

    def asked(*a, **k):
        q = request(*a, **k)
        q["room"]["steps"] = steps
        return q
    with patch.object(home_room, "room", stepped), patch.object(sets, "request", asked):
        yield


def one(p):
    p, folder, check = dict(p), Path(os.environ.get("SIMQ_OUT", ".")), closed.Closed.check
    steps = p.pop("steps", None)

    def checked(box, runs):
        for x in runs:
            keep(x, folder)
        return check(box, runs)
    with built(steps), patch.object(closed.Closed, "check", checked):
        return dict(run.one(p), steps=steps, kept=str(folder))


def kept(batches):
    """[(params, record, npz of the run, what its controller got)] of every run in which a robot moved."""
    from simq import store
    for name in batches:
        for g in store.results(name):
            if g["status"] != "done":
                print("NOT DONE", name, g["params"], (g.get("error") or "")[-300:])
                continue
            for r in g["record"]["runs"]:
                file = Path(g["record"]["kept"]) / f"{r['condition']['name']}.npz"
                if r["executed"] and file.exists():
                    yield g["params"], r, file


def loaded(file):
    """-&gt; (rows of READ, rows of SENT, phase of each command, (program, spec, kinematics), options)"""
    z, more = np.load(file), pickle.loads(zlib.decompress(file.with_suffix(".given").read_bytes()))
    return z["read"], z["sent"], z["names"][z["phase"]], inside.unpack(more["given"]), more["options"]
