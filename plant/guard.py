"""Does the guard (control/guard.py) stop runs that go well, and what does it save in runs that hit something?

one      entry for simq: a job of score.run:one that keeps, per run, every command and every reading as rows of numbers in $SIMQ_OUT, and with them the program as the
         controller got it. ``steps``: [[side, first x, last x, top], ...], boxes that stand on a side return of the true room, 42 mm thick like it. The planner knows of
         them what its picture shows, and nothing says that they are there
most     python -m plant.guard most BATCH [--tasks 15]: the most that the delivered runs of the first so many jobs show, by phase and by kind of phase. The table MOST of the guard
play     python -m plant.guard play BATCH [...] [--guard '{...}'] [--every N] [--only KIND] [--noise '{...}']: gives the guard the kept readings and commands of every run of those batches and says when it stops.
         Until a stop they are those of a run with the guard, so this says exactly whether and when it stops, without physics. What happens after a stop only a run with the guard
         can show. --every N: only each N-th reading, as a slower robot would have them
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
    """robot.home_room.room with the boxes of d["boxes"]. Not "steps": since round 7 that name belongs to a guessed cabinet of several depths (control/see.py)."""
    more = ""
    for n, (sign, a, b, top) in enumerate(d.get("boxes", ())):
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
        q["room"]["boxes"] = steps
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


def lived(file, settings=None, every=1, only=None, noise=None):
    """Generator over a kept run: (guard, reading, phase of the command that was in force). The guard has been told every command before. ``only``: the one kind of reading that it
    looks at. ``noise``: more noise on the readings, {"load": share of full scale, "cell": N, "joint": rad, a tenth of it as m on the lift}, drawn anew for every reading."""
    from control import guard
    rng = np.random.default_rng(zlib.crc32(str(file).encode()))
    read, commands, phase, (_, spec, kin), _ = loaded(file)
    g = guard.Guard(spec, kin, settings or guard.Settings())
    for name in {"lag", "load", "cell", "turn"} - {only} if only else ():
        setattr(g, name, {k: v * np.inf for k, v in getattr(g, name).items()})
    if noise:
        read = read.copy()
        read[:, 3:15] += rng.normal(size=(len(read), 12)) * noise.get("joint", 0.) * np.tile([.1, 1., 1., 1., 1., 1.], 2)
        read[:, 15:27] += rng.normal(size=(len(read), 12)) * noise.get("load", 0.)
        read[:, 31:33] += rng.normal(size=(len(read), 2)) * noise.get("cell", 0.)
    for n in range(min(len(read), len(commands) + 1)):
        if n % every == 0:
            yield g, reading(read[n]), str(phase[n - 1]) if n else ""
        if n < len(commands):                       # all of them, also between two readings: the joints went through them
            g.sent(read[n, 0], api.Command(t=commands[n, 0], q=dict(a=commands[n, 1:7], b=commands[n, 7:13]), jaw={}, phase=str(phase[n])))


def most(batches, first):
    """-> ({phase: [lag by joint, load by joint, cell, turn]}, spec). Of delivered runs alone."""
    out, spec, seen = {}, None, []
    for p, r, file in kept(batches):
        key = json.dumps({k: v for k, v in p.items() if k != "conditions"}, sort_keys=True)
        seen += [key] * (key not in seen)
        if not r["delivered_with_touch"] or seen.index(key) >= first:
            continue
        for g, x, phase in lived(file):
            if phase and x.fresh:
                lag, load, cell, turn = g.measure(x)
                spec = g.spec
                a = out.setdefault(phase, [np.zeros(len(lag)), np.zeros(len(lag)), 0., 0.])
                a[:] = np.maximum(a[0], np.abs(lag)), np.maximum(a[1], load), max([a[2], *map(abs, cell.values())]), max(a[3], turn)
    return out, spec


def table(found, spec, name):
    """One row by role: the larger of the two arms. Of a phase, or of a kind of phase and every kind before it, because holding or touching something can't show less than nothing."""
    from control import guard
    kinds = "air", "hold", "touch"
    of = kinds[:kinds.index(name) + 1] if name in kinds else ()
    rows = [v for k, v in found.items() if k == name or guard.kind(k) in of]
    lag, load = (np.max([r[n] for r in rows], 0).reshape(len(spec.arms), -1).max(0) for n in (0, 1))
    return lag, load, max(r[2] for r in rows), max(r[3] for r in rows)


def words(row):
    lag, load, cell, turn = row
    return "lag " + " ".join(f"{1e3 * x:5.1f}" for x in lag) + "  load " + " ".join(f"{x:.2f}" for x in load[3:]) + f"  cell {cell:4.1f}  turn {1e3 * turn:4.1f}"


def play(batches, settings, every=1, only=None, noise=None):
    """Prints a line for each run that the guard stops or that was not delivered, how soon after the first hit it stops, and how many delivered runs it stops."""
    from control import guard
    good, stopped, near, late = 0, 0, [], []
    for p, r, file in kept(batches):
        met = [h for h in r["metrics"].get("hits") or [] if h["peak_N"] > 10. and {h["part"][1:], h["thing"][1:]} != {"lpad", "rpad"}]
        why = at = None
        for g, x, _ in lived(file, settings, every, only, noise):
            if why := g.check(x):
                at = x.t
                break
        if r["delivered_with_touch"]:
            near.append((round(g.near, 2), r["request"]["task"], r["request"]["index"], r["condition"]["name"]))
        elif met:
            late.append(at - met[0]["start"] if why else np.inf)
        good += r["delivered_with_touch"]
        stopped += bool(r["delivered_with_touch"] and why)
        if why or not r["delivered_with_touch"]:
            first = f"first hit {met[0]['part']} on {met[0]['thing']} at {met[0]['start']:.2f} s" if met else "no hit"
            print(f"  {p['controller']} {r['request']['task']} {r['request']['index']} of {p['set']}{' with a step' if p.get('steps') else ''}, {r['condition']['name']}: "
                  + ("delivered" if r["delivered_with_touch"] else f"not delivered, {first}") + (f"; stops at {at:.2f} s: {why}" if why else "; does not stop"))
    print(f"{good} delivered runs, {stopped} of them stopped for nothing. {settings}" + f", every {every}th reading ({5 * every} ms)" * (every > 1))
    if late:
        print(f"{len(late)} runs with a hit: stopped within 0.35 s of its beginning in {sum(0. <= x < .35 for x in late)}, before it in {sum(x < 0. for x in late)}, later in {sum(.35 <= x < np.inf for x in late)}, never in {sum(x == np.inf for x in late)}; "
              f"s after it: {' '.join(f'{x:.2f}' for x in sorted(late))}")
    print("the nearest that delivered runs came to a limit (1 is at it, for a single reading):", sorted(near, reverse=True)[:5])
    return good, stopped


def hits(before, after):
    """The two numbers by which the guard is judged, for the same runs without and with it. Pads that close on each other are left out."""
    def rows(name):
        return {(p["set"], json.dumps(p.get("steps")), p["controller"], p["index"], r["condition"]["name"]): r for p, r, _ in kept([name])}

    def said(r):
        hs = [h for h in r["metrics"].get("hits") or [] if {h["part"][1:], h["thing"][1:]} != {"lpad", "rpad"}]
        return max([h["peak_N"] for h in hs], default=0.), sum(h["pressed_ms"] for h in hs) / 1e3, max([h["end"] for h in hs], default=0.) - min([h["start"] for h in hs], default=0.)
    a, b = rows(before), rows(after)
    for key in sorted(a.keys() & b.keys(), key=str):
        (n, s, long), (n2, s2, long2) = said(a[key]), said(b[key])
        print(f"  {key[3]} of {key[0]}{' with a step' if key[1] != 'null' else ''}, {key[4]}: {n:.0f} N, {s:.2f} s of contact, {long:.2f} s from the first to the last -> {n2:.0f} N, {s2:.2f} s, {long2:.2f} s; "
              + str(b[key]["metrics"].get("stopped")))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("do", choices=("most", "play", "hits"))
    ap.add_argument("batches", nargs="+")
    ap.add_argument("--tasks", type=int, default=15)
    ap.add_argument("--guard", type=json.loads, default={})
    ap.add_argument("--every", type=int, default=1)
    ap.add_argument("--only", choices=("lag", "load", "cell", "turn"), help="play: the guard looks at this kind of reading alone")
    ap.add_argument("--noise", type=json.loads, help='play: more noise on the readings, e.g. {"load": .1}')
    a = ap.parse_args()
    if a.do == "hits":
        return hits(*a.batches)
    from control import guard
    if a.do == "play":
        return play(a.batches, guard.Settings(**a.guard), a.every, a.only, a.noise)
    found, spec = most(a.batches, a.tasks)
    print("lift in mm, shoulder, elbow, yaw, pitch and roll in mrad, the larger of the two arms; load of yaw, pitch and roll; load cell in N; turn of the robot in mrad")
    for name in sorted(found, key=guard.kind):
        print(f"{guard.kind(name):6s}{name:12s}{words(table(found, spec, name))}")
    for name in ("air", "hold", "touch"):
        lag, load, cell, turn = table(found, spec, name)
        roles = [j.role for j in spec.arms["a"]]
        print(f'    {name}=dict(lag=dict({", ".join(f"{k}={x:.4f}" for k, x in zip(roles, lag))}), load=dict({", ".join(f"{k}={x:.2f}" for k, x in zip(roles, load) if x)}), cell={cell:.1f}, turn={turn:.4f}),')


if __name__ == "__main__":
    main()
