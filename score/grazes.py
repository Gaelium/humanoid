"""Contacts that the collision rule leaves out, looked for at every physics step. It judges nothing and changes no verdict.

robot/monitor.py looks at the contacts once per 5 ms and calls it a collision after 20 ms without a break: four looks in a row. A part that
bounces off a panel, or that slides and chatters, can press hard for a long time and never fill four looks. This repeats runs of a
finished batch through score.run:one with a second observer beside the scorer's, which reads the forbidden contacts after every step.

    python -m score.grazes jobs --parts 40 > jobs.jsonl         the requests of dev150, both controllers, as base02
    python -m simq submit --batch NAME --track pkg2 --entry score.grazes:one --jobs jobs.jsonl --timeout 3000
    python -m score.grazes show NAME [NAME ...]                 against score/results/base02.json, final states included

One graze is one pair of geoms, from its first contact to a pause of more than GAP. "counted" says whether one of its looks belongs to four in a
row, whatever part the others came from. All forces are normal forces in N, all runs are simulated.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
from unittest.mock import patch

import mujoco as mj
import numpy as np

from . import conditions, run, sets
from .observe import TIP

GAP = .02               # s
ENOUGH = 4              # looks in a row that make a collision
KEPT = 40               # grazes written out per run and kind, the hardest ones
KINDS = ("room", "tip", "article", "robot")     # what was met; tip: the supporting surface, by a fingertip
LIMITS = (0., 1., 5., 10., 50.)


class Grazes:
    def __init__(self):
        self.robot, self.seen, self.open, self.looks = None, [], {}, []

    def _start(self, robot):
        """bad[a, b]: robot/monitor.py would call this contact a collision if it lasted."""
        self.robot, m, mon = robot, robot.m, robot.mon
        own = np.isin(np.arange(m.ngeom), list(mon.robot))
        bad = own[:, None] | own[None, :]
        for a, b in [*robot.task.allowed, *((a, mon.floor) for a in mon.ground)]:
            bad[a, b] = bad[b, a] = False
        self.alias = np.arange(m.ngeom)
        for a, b in (mon.pad_alias or {}).items():
            self.alias[a] = b
        self.bad, self.own, self.wrench = bad[np.ix_(self.alias, self.alias)], own, np.zeros(6)

    def __call__(self, robot, t, phase, closed, pairs):
        if self.robot is None:
            self._start(robot)
        self.phase = phase
        self.look(t, True)

    def near(self, robot):
        return True

    def between(self, robot, t):
        self.look(t, False)

    def look(self, t, tick):
        v = self.robot.v
        pairs = v.contact.geom
        hit = np.flatnonzero(self.bad[pairs[:, 0], pairs[:, 1]])
        if not len(hit):
            return
        force = Counter()
        for j in hit:
            a, b = (int(self.alias[x]) for x in pairs[j])
            mj.mj_contactForce(self.robot.m, v, j, self.wrench)
            force[(b, a) if self.own[b] and not self.own[a] else (a, b)] += max(0., float(self.wrench[0]))
        for k, f in force.items():
            z = self.open.get(k)
            if z is None or t - z["end"] > GAP + 1e-8:
                z = self.open[k] = dict(pair=k, phase=self.phase, start=t, end=t, steps=0, peak_N=0., Ns=0., looks=[])
                self.seen.append(z)
            z["end"], z["steps"], z["peak_N"], z["Ns"] = t, z["steps"] + (f > 0.), max(z["peak_N"], f), z["Ns"] + f * self.robot.dt
            z["looks"] += [len(self.looks)] * tick
        if tick:
            self.looks.append(t)

    def report(self):
        """The hardest KEPT grazes of each kind, and how many there were."""
        long, first = set(), 0
        for i, t in enumerate(self.looks):
            if i and t - self.looks[i - 1] > .0075:
                first = i
            if i - first + 1 >= ENOUGH:
                long.update(range(first, i + 1))
        task, name = self.robot.task, lambda i: self.robot.m.geom(i).name

        def kind(a, b):
            return "tip" if name(a)[2:] in TIP and b in task.support else "article" if b in task.object else "robot" if self.own[b] else "room"
        out = [dict(kind=kind(*z["pair"]), part=name(z["pair"][0]), thing=name(z["pair"][1]), phase=z["phase"],
                    start=round(z["start"], 5), end=round(z["end"], 5), pressed_ms=round(1e3 * z["steps"] * self.robot.dt, 2), looks=len(z["looks"]), peak_N=round(z["peak_N"], 2),
                    Ns=round(z["Ns"], 4), counted=bool(long & set(z["looks"]))) for z in self.seen]
        kept = [z for k in KINDS for z in sorted((z for z in out if z["kind"] == k), key=lambda z: -z["peak_N"])[:KEPT]]
        return dict(number=dict(Counter(z["kind"] for z in out)), uncounted=dict(Counter(z["kind"] for z in out if not z["counted"])), kept=sorted(kept, key=lambda z: z["start"]))


def one(p):
    """``tries``: jobs of score.run:one."""
    out, make = [], run.build
    for x in p["tries"]:
        made = []

        def build(*given, **kw):
            made.append(Grazes())
            return make(*given, **dict(kw, observers=(*kw["observers"], made[-1])))
        with patch.object(run, "build", build):
            rows = run.one(x)["runs"]
        moved = [z for z in made if z.robot]            # the robot of the decoy world never moves
        for r, z in zip(sorted((r for r in rows if r["executed"]), key=lambda r: r["metrics"]["order"]), moved, strict=True):
            out.append(dict(controller=r["controller"], index=r["request"]["index"], task=r["request"]["task"], condition=r["condition"]["name"], final=r["hashes"]["final"], stepper=r["stepper"],
                            delivered_with_touch=r["delivered_with_touch"], strict=r["strict"], collision=r["event_s"].get("collision"), **z.report()))
    return dict(grazes=out)


def show(names, reference):
    """What was left out, in delivered runs first."""
    from simq import store
    key = lambda r: (r["controller"], r["index"], r["condition"])
    old = {key(r): r for r in json.loads(reference.read_text())["runs"]}
    lines = [x for n in names for x in store.results(n)]
    rows = {key(r): r for x in lines if x["status"] == "done" for r in x["record"]["grazes"]}
    ran = {k for k, r in old.items() if r["executed"]}
    print(f"{len(rows)} simulated runs of {len(ran)} executed ones in {reference.name} ({len(old)} with the refused), {sum(x['status'] != 'done' for x in lines)} jobs without a result")
    print(f"same final state and verdict in {sum(r['final'] == old[k]['final'] and r['delivered_with_touch'] == old[k]['delivered_with_touch'] for k, r in rows.items())} of {len(rows)}, steppers {dict(Counter(r['stepper'] for r in rows.values()))}")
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


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("do", choices=("jobs", "show"))
    ap.add_argument("batches", nargs="*")
    ap.add_argument("--parts", type=int, default=40)
    ap.add_argument("--reference", type=Path, default=Path(__file__).with_name("results") / "base02.json")
    a = ap.parse_args()
    if a.do == "show":
        return show(a.batches, a.reference)
    ran = {(r["controller"], r["index"]) for r in json.loads(a.reference.read_text())["runs"] if r["executed"]}
    tries = [dict(set=sets.DEV, index=i, controller=c, conditions=list(conditions.MAIN)) for i in range(150) for c in ("known", "camera") if (c, i) in ran]
    for k in range(a.parts):
        print(json.dumps(dict(tries=tries[k::a.parts])))


if __name__ == "__main__":
    main()
