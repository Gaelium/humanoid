"""Every contact that the collision monitor calls forbidden, read after every physics step (0.25 ms).

robot/monitor.py looks at the contacts once per 5 ms and calls it a collision after 20 ms without a break: four looks in a row. A part that
bounces off a panel, or that slides and chatters, can press hard for a long time and never fill four looks. ``Grazes`` sees them all. It is
the second observer of every run of score.run and only reads. For the compiled stepper rig/contacts.c looks after each step, which costs far
less than stopping there (``cost``); for the Python stepper, or without that build, numpy does the same (``watch``).

One graze is one pair of geoms, from its first contact to a pause of more than GAP. Its force is the normal force summed over all contact points
of the pair, in N. A finger is three shapes that count as one part. A run keeps the hits (metrics.hits): the grazes above verdict.HIT_N of anything
but a fingertip on the supporting surface. That one has its own rule (score/observe.py). A hit costs the headline and nothing else (score/verdict.py).

A batch from before 23 December 13:00 UTC has no such list. It can be scanned afterwards: its jobs are run again, and where the final state
is the same to the bit, the hits belong to the old row as well, and so does what score/press.py saw.

    python -m score.grazes jobs BATCH --parts 40 > jobs.jsonl            the jobs of BATCH with all their options, in 40 bundles
    python -m simq submit --batch SCAN --track pkg2 --entry score.grazes:one --jobs jobs.jsonl --timeout 3000
    python -m score.grazes show BATCH SCAN                               what the 20 ms rule leaves out
    python -m score.grazes join BATCH SCAN --name NEW                    BATCH judged by the rules of today, as batch NEW

Of a run that is in two of the scans, ``join`` takes the later one. base03 is base02 with pkg2-r4graze and, for the 79 jobs in which two fingers of a hand
pressed on each other, pkg2-r6finger: the scans before 23 December 16:00 UTC had split the force of such a pair over two rows.

Submit the scan from a commit that has the controller and planners of BATCH, so a batch of package 3 from its own branch. ``join`` never touches
BATCH. A run whose final state differs keeps its old verdict and has no list, and then score.table and compare use the old rule and say so.
All runs are simulated.
"""
import argparse
from collections import Counter
import copy
import ctypes as ct
from functools import lru_cache
import json
from pathlib import Path
import subprocess
import time
from types import SimpleNamespace
from unittest.mock import patch
import weakref

import mujoco as mj
import numpy as np

from rig import native, record

from . import verdict
from .observe import GAP, TIP, began
from .press import Hold, Press

ENOUGH = 4              # looks in a row that make a collision
KEPT = 40               # grazes written out per run and kind, the hardest ones
HITS = 60               # hits written out per run: the first, and the hardest
KINDS = ("room", "tip", "article", "robot")     # what was met; tip: the supporting surface, by a fingertip
LIMITS = (0., 1., 5., 10., 50.)
ROOM = 256              # pairs of geoms that touch within one tick


class Row(ct.Structure):
    _fields_ = [(n, ct.c_int) for n in ("a", "b")] + [(n, ct.c_longlong) for n in ("first", "last", "pressed")] + [(n, ct.c_double) for n in ("now", "peak", "sum")]


class Eye(ct.Structure):
    _fields_ = [(n, ct.c_void_p) for n in ("m", "d", "step", "force", "bad", "own", "alias", "rows")] + [(n, ct.c_longlong) for n in ("at", "tick", "looked")] \
        + [(n, ct.c_int) for n in ("n", "room", "lost", "blank")] + [("next", ct.c_void_p), ("hold", ct.c_void_p)]


def address(f):
    return ct.cast(f, ct.c_void_p).value


@lru_cache(None)
def _prepared(lib, physics):
    if [lib.layout(n) for n in range(4)] != [mj.mj_version(), *map(ct.sizeof, (Eye, Row, Hold))]:
        return None, None, "rig/contacts.c was built for another MuJoCo or layout"
    lib.look.argtypes, lib.add.argtypes, lib.drop.argtypes = [ct.c_void_p, ct.c_longlong], [ct.c_void_p], [ct.c_void_p]
    lib.look.restype = lib.add.restype = lib.drop.restype = None
    return lib, physics, None


def library():
    """-> (rig/contacts.c, MuJoCo library, None) or (None, None, reason)."""
    lib, physics, why = native.opened("contacts")
    return (None, None, why) if why else _prepared(lib, physics)


def _shut(lib, eye, kernel, *_held):
    """The kernel calls mj_step itself again."""
    kernel.step = eye.step
    lib.drop(ct.addressof(eye))


class Grazes:
    def __init__(self, scale=False):
        self.robot, self.seen, self.open, self.looks, self.eye, self.read, self.phase = None, [], {}, [], None, 0, ""
        self.press = Press(scale)           # looks through the same eye

    # --- looking -------------------------------------------------------------------------------
    def _start(self, robot):
        self.robot, m, mon = robot, robot.m, robot.mon
        self.own = np.isin(np.arange(m.ngeom), list(mon.robot)).astype(np.uint8)
        self.alias = np.arange(m.ngeom, dtype=np.int32)
        for a, b in (mon.pad_alias or {}).items():
            self.alias[a] = b
        self.bad, self.wrench, self.dt = np.zeros((m.ngeom, m.ngeom), np.uint8), np.zeros(6), robot.dt
        self._allow()
        self._attach()
        self.press.start(robot, self.eye)

    def _allow(self):
        """bad[a, b]: robot/monitor.py would call this contact a collision if it lasted. A robot may change what is allowed during a run."""
        own, mon = self.own > 0, self.robot.mon
        self.allowed = frozenset(self.robot.task.allowed)
        bad = own[:, None] | own[None, :]
        for a, b in [*self.allowed, *((a, mon.floor) for a in mon.ground)]:
            bad[a, b] = bad[b, a] = False
        self.bad[:] = bad[np.ix_(self.alias, self.alias)]

    def _attach(self):
        """Let rig/contacts.c look after every step of the compiled stepper, if there is one and nobody else looks through it."""
        s, (lib, physics, _) = self.robot.stepper, library()
        if lib is None or getattr(s, "name", None) != "c" or s.k.step == address(lib.step):
            return
        self.rows, r = (Row * ROOM)(), self.robot
        self.eye = eye = Eye(m=r.m._address, d=r.v._address, step=s.k.step, force=address(physics.mj_contactForce), bad=self.bad.ctypes.data, own=self.own.ctypes.data,
                             alias=self.alias.ctypes.data, rows=ct.addressof(self.rows), at=r.i + 1, tick=r.i + r.count, room=ROOM)
        lib.add(ct.addressof(eye))
        s.k.step = address(lib.step)
        self.lib = lib
        self.close = weakref.finalize(self, _shut, lib, eye, s.k, self.rows, self.bad, self.own, self.alias)

    def __call__(self, robot, t, phase, closed, pairs):
        if self.robot is None:
            self._start(robot)
        self.take(False)                    # what the steps since the last tick saw belongs to the phase of then
        self.press.tick(phase)
        self.phase = phase
        if robot.task.allowed != self.allowed:
            self._allow()
        if self.eye is None:
            return self.watch(t, True, robot.i)
        self.lib.look(ct.addressof(self.eye), robot.i)      # this step after the monitor, with what is allowed now
        self.take(True)
        self.eye.tick = robot.i + robot.count

    def near(self, robot):
        """Must the robot stop after every step for ``between``?"""
        if self.eye is not None and robot.stepper.python is not None:       # the Python stepper took over in the middle of the run
            self.take(False)
            self.read += self.eye.looked - self.eye.lost
            self.close()
            self.eye = None
        return self.eye is None

    def between(self, robot, t):
        self.watch(t, False, round(t / robot.dt))

    def take(self, tick):
        """The rows of rig/contacts.c. ``tick``: they come from a look of the monitor."""
        if self.eye is None or not self.eye.n:
            return
        for r in self.rows[:self.eye.n]:
            self.add((r.a, r.b), r.first * self.dt, r.last * self.dt, r.pressed, r.peak, r.sum, tick)
        self.eye.n = 0
        if tick:
            self.looks.append(self.robot.i * self.dt)

    def watch(self, t, tick, step=0):
        """The same in numpy, for the step that has just been made."""
        self.press.watch(step)
        v = self.robot.v
        pairs, force = v.contact.geom, Counter()
        self.read += 1
        for j in np.flatnonzero(self.bad[pairs[:, 0], pairs[:, 1]]):
            a, b = (int(self.alias[x]) for x in pairs[j])
            mj.mj_contactForce(self.robot.m, v, j, self.wrench)
            force[(b, a) if self.own[b] and (not self.own[a] or b < a) else (a, b)] += max(0., float(self.wrench[0]))      # two fingers come in either order
        for k, f in force.items():
            self.add(k, t, t, int(f > 0.), f, f, tick)
        if tick and force:
            self.looks.append(t)

    def add(self, k, first, last, pressed, peak, total, tick):
        z = self.open.get(k)
        if z is None or first - z["end"] > GAP + 1e-8:
            z = self.open[k] = dict(pair=k, phase=self.phase, start=first, end=last, steps=0, peak_N=0., Ns=0., looks=[])
            self.seen.append(z)
        z["end"], z["steps"], z["peak_N"], z["Ns"] = last, z["steps"] + pressed, max(z["peak_N"], peak), z["Ns"] + total * self.dt
        z["looks"] += [len(self.looks)] * tick

    # --- telling -------------------------------------------------------------------------------
    def unread(self):
        """Physics steps that nobody looked at. More than none only when something has got in between, and then the list proves nothing."""
        return max(0, self.robot.i - self.read - (self.eye.looked - self.eye.lost if self.eye is not None else 0))

    def all(self):
        """Every graze in the order of its start. "counted" says whether one of its looks belongs to four in a row, whatever part the others came from."""
        self.take(False)
        long, first = set(), 0
        for i, t in enumerate(self.looks):
            if i and t - self.looks[i - 1] > .0075:
                first = i
            if i - first + 1 >= ENOUGH:
                long.update(range(first, i + 1))
        task, name = self.robot.task, lambda i: self.robot.m.geom(i).name

        def kind(a, b):
            return "tip" if name(a)[2:] in TIP and b in task.support else "article" if b in task.object else "robot" if self.own[b] else "room"
        return sorted((dict(kind=kind(*z["pair"]), part=name(z["pair"][0]), thing=name(z["pair"][1]), phase=z["phase"],
                            start=round(z["start"], 5), end=round(z["end"], 5), pressed_ms=round(1e3 * z["steps"] * self.dt, 2), looks=len(z["looks"]), peak_N=round(z["peak_N"], 2),
                            Ns=round(z["Ns"], 4), counted=bool(long & set(z["looks"]))) for z in self.seen), key=lambda z: z["start"])

    def found(self):
        """For metrics: the hits, or None when a step was missed."""
        if n := self.unread():
            return dict(hits=None, unread_steps=n)
        return hits(self.all())

    def spans(self):
        return spans(self.all())

    def at(self, t):
        """The contact that the accident dated ``t`` began with, or None. For score/why.py; no verdict asks for it."""
        mine = [z for z in self.all() if t is not None and z["start"] <= t + .0051 and z["end"] >= t - 1e-4]
        return min(mine, key=lambda z: (z["start"], z["part"], z["thing"]), default=None)

    def report(self):
        """The hardest KEPT grazes of each kind, and how many there were."""
        out = self.all()
        kept = [z for k in KINDS for z in sorted((z for z in out if z["kind"] == k), key=lambda z: -z["peak_N"])[:KEPT]]
        return dict(number=dict(Counter(z["kind"] for z in out)), uncounted=dict(Counter(z["kind"] for z in out if not z["counted"])), kept=sorted(kept, key=lambda z: z["start"]))


def hits(rows):
    """What counts against the headline: the first hit and the hardest, by start, and how many there were."""
    all_ = sorted((z for z in rows if z["kind"] != "tip" and z["peak_N"] > verdict.HIT_N), key=lambda z: (z["start"], z["part"], z["thing"]))
    kept = sorted(range(len(all_)), key=lambda i: (i > 0, -all_[i]["peak_N"]))[:HITS]
    return dict(hits=[all_[i] for i in sorted(kept)], hit_count=len(all_))


def spans(rows):
    """(first, last) contact of everything but a fingertip on the supporting surface, for observe.began."""
    return [(z["start"], z["end"]) for z in rows if z["kind"] != "tip"]


# --- a batch from before the rule -------------------------------------------------------------------
def key(r):
    from . import table
    return table.who(r), r["request"]["set"], r["request"]["index"], r["condition"]["name"]


def one(p):
    """``tries``: jobs of score.run:one. -> {"grazes": [one row for every run in which the robot moved]}"""
    from . import run, table
    out = []
    for x in p["tries"]:
        for r in run.one(dict(x, contacts="all"))["runs"]:
            if "grazes" in r["metrics"]:
                m, old = r["metrics"], verdict.by_the_old_rule(r)       # what an old batch can be held against
                out.append(dict(controller=r["controller"], who=table.who(r), set=r["request"]["set"], index=r["request"]["index"], task=r["request"]["task"], condition=r["condition"]["name"],
                                final=r["hashes"].get("final"), stepper=r["stepper"], delivered_with_touch=old["delivered_with_touch"], delivered=old["delivered"], strict=old["strict"],
                                collision=r["event_s"].get("collision"), now=dict(hits=m["hits"], hit_count=m.get("hit_count"), accident_s=m["observed"]["accident_s"], press=m["press"]),
                                **{k: m[k] for k in ("unread_steps",) if k in m}, **m["grazes"]))
    return dict(grazes=out)


def batch(name):
    """Result lines of a batch of score.run:one."""
    from . import table
    lines = table.lines(name)
    for x in lines:
        if x["status"] == "done" and "runs" not in (x["record"] or {}):
            raise ValueError(table.strange(name, x))
    if not lines:
        raise ValueError(f"{name} has no results")
    return lines


def jobs(name, parts):
    """The jobs in which a robot moved, in the order of the batch. A refused or failed job stays what it is."""
    tries = [x["params"] for x in sorted(batch(name), key=lambda x: (x["params"].get("index", 0), x["job"] if "job" in x else 0))
             if x["status"] == "done" and any(r["executed"] for r in x["record"]["runs"])]
    return [dict(tries=tries[k::parts]) for k in range(min(parts, len(tries)))]


def scanned(names):
    """-> ({key: row}, jobs without a result)"""
    from . import table
    lines = [dict(x, batch=n) for n in names for x in table.lines(n)]
    rows = {(r.get("who", r["controller"]), r.get("set", "dev150"), r["index"], r["condition"]): dict(r, scan=x["batch"], commit=x.get("commit"))
            for x in lines if x["status"] == "done" for r in x["record"]["grazes"]}
    return rows, sum(x["status"] != "done" for x in lines)


def same(r, g):
    """Did the scan repeat this very run, and did it see all of it? A scan of today says what the rules say of it (``now``). One of round 4 has only its
    grazes, and they must be all there; a fingertip's may be cut, for the record has its touches."""
    return bool(g and g["final"] and g["final"] == r["hashes"].get("final") and not g.get("unread_steps")
                and ("now" in g or all(g["number"].get(k, 0) <= KEPT for k in KINDS if k != "tip")))


def rejudge(r, g=None):
    """A record by the rules of today, with the grazes of its scan ``g``. -> (record, whether the hits are known)"""
    r, known = copy.deepcopy(r), not r["executed"] or same(r, g)
    if r["executed"] and known:
        seen, now = r["metrics"]["observed"], g.get("now")
        if now:
            seen["accident_s"] = now["accident_s"]
        elif seen["accident_s"] is not None:
            seen["accident_s"] = began(seen["accident_s"], [*spans(g["kept"]), *((z["start"], z["end"]) for z in seen["touches"] if not z["deliberate"])])
        r["metrics"].update({k: now[k] for k in ("hits", "hit_count", "press") if k in now} if now else hits(g["kept"]))
    return record.check(verdict.judge(r)) if known else r, known


def differ(a, b, at=""):
    """[(place, old, new)] of every value that both have and that is not the same."""
    if isinstance(a, dict) and isinstance(b, dict):
        return [z for k in a.keys() & b.keys() for z in differ(a[k], b[k], f"{at}.{k}" if at else k)]
    if isinstance(a, list) and isinstance(b, list) and len(a) == len(b):
        return [z for i, (x, y) in enumerate(zip(a, b)) for z in differ(x, y, f"{at}.{i}")]
    return [] if a == b else [(at, a, b)]


COLUMNS = ("delivered_with_touch", "delivered", "strict")


def join(name, scans, new, again=False):
    """Writes the batch ``new`` beside ``name`` and says every row that differs."""
    from simq import store

    from . import table
    lines, (found, lost) = batch(name), scanned(scans)
    path = store.HOME / "results" / f"{new}.jsonl"
    if store.connect().execute("select 1 from batches where name=?", (new,)).fetchone():
        raise ValueError(f"{new} is a batch of the queue. Take another name")
    if path.exists() and not again:
        raise ValueError(f"{path} is there already. Say --again to write it anew")
    if n := table.unfinished([name]):           # a comparison would take the new batch for whole
        raise ValueError(f"{name} is not finished: {n} jobs are open")
    commit = subprocess.run(["git", "describe", "--always", "--dirty", "--abbrev=40", "--exclude=*"], cwd=Path(__file__).parent, capture_output=True, text=True).stdout.strip()
    out, changed, n = [], [], Counter()
    for x in lines:
        made = dict(rows=[name, x.get("commit")], hits=sorted({(g["scan"], g["commit"]) for r in x["record"]["runs"] if (g := found.get(key(r)))}) if x["status"] == "done" else [], judged=commit)
        runs = []
        for r in x["record"]["runs"] if x["status"] == "done" else ():
            z, known = rejudge(r, found.get(key(r)))
            runs.append(z)
            n.update(rows=1, executed=r["executed"], unknown=not known, **{f"{c} {w}": y[c] for c in COLUMNS for w, y in (("before", r), ("after", z))})
            if d := differ(r, z):
                changed.append((r, z, d))
        out.append(dict(x, batch=new, made=made, **({"record": dict(x["record"], runs=runs)} if runs else {})))
    print(f"{name} with the hits of {', '.join(scans)}: {n['rows']} simulated runs in {len(lines)} jobs, {n['executed']} executed; hits known in {n['executed'] - n['unknown']} of these, {lost} scan jobs without a result")
    if n["unknown"]:
        print(f"NOT KNOWN in {n['unknown']}: no scan, another final state, or a cut list. These rows keep their old verdict, and any table or comparison with them uses the old rule")
    for c in COLUMNS:
        print(f"  {c:21s}{n[c + ' before']:5d} -> {n[c + ' after']:5d}   {sum(r[c] != z[c] for r, z, _ in changed)} rows changed")
    if any(r[c] != z[c] for r, z, _ in changed for c in COLUMNS[1:]):
        raise ValueError("delivered or strict would change. Nothing was written")
    words = lambda r: f"{key(r)[0]:8s}{r['request']['index']:4d} {r['condition']['name']:11s}{r['request']['task']:10s}"
    for title, test in (("headline", lambda p: p == "delivered_with_touch"), ("cause", lambda p: p == "cause"), ("date of the accident", lambda p: p.endswith("accident_s")),
                        ("anything else", lambda p: p not in ("delivered_with_touch", "cause", "metrics.stage", "metrics.observed.accident_s"))):
        some = [(r, z, [q for q in d if test(q[0])]) for r, z, d in changed]
        some = [q for q in some if q[2]]
        print(f"{title}: {len(some)} rows differ")
        for r, z, d in some:
            first = (z["metrics"].get("hits") or [None])[0]
            print("  " + words(r) + ", ".join(f"{p.split('.')[-1]} {a} -> {b}" for p, a, b in d)
                  + (f"; {len(z['metrics']['hits'])} hits, the first at {first['start']} s: {first['part']} on {first['thing']}, {first['peak_N']} N, {first['pressed_ms']} ms, {first['Ns']} Ns" if first and title != "date of the accident" else ""))
    path.write_text("".join(json.dumps(x) + "\n" for x in out))
    print(f"written: {path}")
    return out


def show(name, scans):
    """What the 20 ms rule leaves out, in delivered runs first."""
    old = {key(r): r for x in batch(name) if x["status"] == "done" for r in x["record"]["runs"]}
    rows, lost = scanned(scans)
    rows = {k: r for k, r in rows.items() if k in old}
    ran = {k for k, r in old.items() if r["executed"]}
    print(f"{len(rows)} simulated runs of {len(ran)} executed ones in {name} ({len(old)} with the refused), {lost} jobs without a result")
    print(f"same final state and verdict in {sum(r['final'] == old[k]['hashes'].get('final') and r['delivered_with_touch'] == verdict.headline(old[k], hits=False) for k, r in rows.items())} of {len(rows)}, steppers {dict(Counter(r['stepper'] for r in rows.values()))}")
    for kind in KINDS:
        print(f"\nleft out by the 20 ms rule, {kind}: runs with one above so many N, delivered with touch / strict / not delivered")
        left = {k: [z for z in r["kept"] if not z["counted"] and z["kind"] == kind] for k, r in rows.items()}
        for limit in LIMITS:
            some = [rows[k] for k, zs in left.items() if any(z["peak_N"] > limit for z in zs)]
            good = sum(r["delivered_with_touch"] for r in some)
            print(f"  {limit:4.0f} N: {len(some):4d} runs, {good} / {sum(r['strict'] for r in some)} / {len(some) - good}")
        for k, zs in left.items():
            if rows[k]["delivered_with_touch"]:
                for z in zs:
                    print("  DELIVERED", *k, rows[k]["task"], json.dumps(z))
    return rows


# --- what it costs ----------------------------------------------------------------------------------
class Blind(Grazes):
    """Sees nothing, as before the rule."""
    def __call__(self, robot, *_):
        self.robot = robot

    def near(self, robot):
        return False

    def found(self):
        return {}

    def spans(self):
        return []


class Unmoved:
    """score/way.py that looks at nothing."""
    def __call__(self, *_):
        pass

    def report(self):
        return None


class Unpressed(Grazes):
    """Grazes without score/press.py."""
    def __init__(self):
        super().__init__()
        self.press = SimpleNamespace(start=lambda *_: None, tick=lambda *_: None, watch=lambda *_: None, found=lambda *_: {})


def cost(p):
    """simq entry. The jobs ``tries`` of score.run:one, ``times`` times without Grazes, with it but without the press, with both, and with score/way.py too, in turn: seconds
    of each run, wall and CPU of this process. ``kinds``: only these."""
    from . import run
    from .way import Way
    kinds = dict(blind=(Blind, Unmoved), grazes=(Unpressed, Unmoved), press=(Grazes, Unmoved), way=(Grazes, Way))
    kinds = {k: kinds[k] for k in p.get("kinds", kinds)}
    out = []
    for x in p["tries"]:
        for n in range(p.get("times", 4)):
            for name in (*kinds,)[::1 - 2 * (n % 2)]:
                with patch.object(run, "Grazes", kinds[name][0]), patch.object(run, "Way", kinds[name][1]):
                    t = time.process_time()
                    rs = [r for r in run.one(x)["runs"] if r["executed"]]
                    out.append(dict(index=x["index"], controller=x["controller"], what=name, cpu_s=round(time.process_time() - t, 3), sim_s=[r["sim_s"] for r in rs], ended_s=[r["metrics"]["end_s"] for r in rs],
                                    final=[r["hashes"].get("final") for r in rs], hits=[r["metrics"].get("hit_count") for r in rs]))
    return dict(cost=out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("do", choices=("jobs", "show", "join"))
    ap.add_argument("batch", help="the batch that was scored before the rule")
    ap.add_argument("scans", nargs="*")
    ap.add_argument("--parts", type=int, default=40)
    ap.add_argument("--name", help="of the new batch")
    ap.add_argument("--again", action="store_true", help="write over an earlier result of join")
    a = ap.parse_args()
    try:
        if a.do == "jobs":
            print("\n".join(map(json.dumps, jobs(a.batch, a.parts))))
        elif not a.scans or a.do == "join" and not a.name:
            raise ValueError("Name the batch of the scan" + " and --name for the new one" * (a.do == "join"))
        elif a.do == "show":
            show(a.batch, a.scans)
        else:
            join(a.batch, a.scans, a.name, a.again)
    except ValueError as error:
        raise SystemExit(str(error))


if __name__ == "__main__":
    main()
