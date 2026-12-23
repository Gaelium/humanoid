"""Fifth check: my own reading of the contacts in the same run as the writer's rig/contacts.c, and my own verdict and date from it. Simulated.

    python -m check_fifth.raw jobs > jobs.jsonl         entry check_fifth.raw:many
    python -m check_fifth.raw show BATCH [...]

A wrapper round the compiled stepper makes every physics step alone and looks at the contacts after it. What is forbidden comes from names and
bodies, not from task.allowed. The idea is that of check_fourth/hits.py; the code is new. It also adds up what no rule looks at: the force of all
forbidden pairs together at one step, and of the article on furniture.
"""
from collections import Counter
import json
import sys
from unittest.mock import patch

import mujoco as mj
import numpy as np

from .rows import rows, runs

MADE = []
TIP, SURFACE, BREAK = ("pad", "strip", "nose"), ("surface", "draining_board", "basin"), .02


class Both:
    """The compiled stepper step by step. Everything the scorer asks of a stepper goes to the real one, so rig/contacts.c hangs in it as always."""

    def __init__(self, robot):
        from rig import kernel
        self.inner, self.r, self.steps, self.seen, self.live, self.looks = kernel.CStepper(robot), robot, 0, [], {}, []
        self.sum = self.beside = (0., None)     # (N, time): all forbidden pairs but fingertips on the support together; article on anything but robot and support
        self.names, self.w = None, np.zeros(6)
        MADE.append(self)

    def __getattr__(self, name):
        return getattr(self.__dict__["inner"], name)

    def block(self, i, n):
        for j in range(i, i + n):
            self.inner.block(j, 1)
            self.look(j)

    def begin(self):
        m, task = self.r.m, self.r.task
        self.names = [m.geom(i).name for i in range(m.ngeom)]
        base, item = m.body("base").id, m.body("article").id
        root = [int(m.body_rootid[m.geom_bodyid[i]]) for i in range(m.ngeom)]
        self.robot, self.item = {i for i, x in enumerate(root) if x == base}, {i for i, x in enumerate(root) if x == item}
        self.finger = {i for i, n in enumerate(self.names) if n[:2] in ("al", "ar", "bl", "br") and n[2:] in TIP}
        self.support = {i for i, n in enumerate(self.names) if n in SURFACE}
        self.may_hold = {i for i in self.item if self.names[i] == ("bar" if task.furniture else "grip" if task.k == "palmbrush" else self.names[i])}
        self.wheels = {i for i, n in enumerate(self.names) if n in ("lefttire", "righttire", "caster")}
        self.floor = self.names.index("floor")

    def look(self, j):
        if self.names is None:
            self.begin()
        self.steps += 1
        r, t, force = self.r, j * self.r.dt, {}
        together = beside = 0.
        for k, (a, b) in enumerate(r.v.contact.geom.tolist()):
            if a not in self.robot and b not in self.robot:
                if (a in self.item) != (b in self.item) and not {a, b} & self.support:
                    mj.mj_contactForce(r.m, r.v, k, self.w)
                    beside += max(0., float(self.w[0]))
                continue
            if b in self.robot and a not in self.robot:
                a, b = b, a
            if a in self.wheels and b == self.floor or a in self.finger and b in self.may_hold:
                continue
            mj.mj_contactForce(r.m, r.v, k, self.w)
            f = max(0., float(self.w[0]))
            p = tuple(self.names[x][:2] + "pad" if x in self.finger else self.names[x] for x in (a, b))
            p = p if not (b in self.robot and p[1] < p[0]) else p[::-1]
            tip = a in self.finger and b in self.support
            force[p, tip] = force.get((p, tip), 0.) + f
            together += f * (not tip)
        self.sum, self.beside = max(self.sum, (together, t), key=lambda z: z[0]), max(self.beside, (beside, t), key=lambda z: z[0])
        look = j % r.count == 0
        if look and force:
            self.looks.append(j // r.count)
        for (p, tip), f in force.items():
            z = self.live.get((p, tip))
            if z is None or t - z["end"] > BREAK + 1e-9:
                z = self.live[p, tip] = dict(pair=list(p), tip=tip, start=t, end=t, steps=0, peak=0.)
                self.seen.append(z)
            z["end"], z["steps"], z["peak"] = t, z["steps"] + (f > 0.), max(z["peak"], f)

    def date(self):
        """First contact of the block that filled four looks in a row, any part; pauses up to 20 ms are bridged. Right when no touch is deliberate."""
        row = []
        for n in self.looks:
            row = [*row, n] if row and n == row[-1] + 1 else [n]
            if len(row) == 4:
                break
        else:
            return None
        at = t = row[0] * self.r.count * self.r.dt
        while True:
            back = min((z["start"] for z in self.seen if z["start"] <= at and z["end"] >= at - BREAK - 1e-6), default=at)
            if back >= at - 1e-9:
                return round(min(at, max(0., t - .005)), 5)
            at = back

    def report(self):
        tidy = lambda z: dict(z, start=round(z["start"], 5), end=round(z["end"], 5), peak=round(z["peak"], 2))
        rest = [z for z in self.seen if not z["tip"]]
        return dict(steps=self.steps, needed=self.r.i, date=self.date(), together_N=round(self.sum[0], 2), together_s=self.sum[1], beside_N=round(self.beside[0], 2), beside_s=self.beside[1],
                    tip_N=round(max((z["peak"] for z in self.seen if z["tip"]), default=0.), 2), grazes=len(rest), hits=sorted((tidy(z) for z in rest if z["peak"] > 10.), key=lambda z: (z["start"], z["pair"])))


def many(p):
    from rig import g7
    from score import run
    out = []
    for x in p["jobs"]:
        MADE.clear()
        with patch.dict(g7.STEPPERS, c=Both):
            rs = run.one(x)["runs"]
        moved = [z for z in MADE if z.steps]
        for r, z in zip(sorted((r for r in rs if r["executed"]), key=lambda r: r["metrics"]["order"]), moved, strict=True):
            if z.r.metrics["final_sha256"] != r["hashes"]["final"]:
                raise ValueError("runs and readings do not belong together")
            m = r["metrics"]
            out.append(dict(controller=r["controller"], options=r["options"], index=r["request"]["index"], task=r["request"]["task"], condition=r["condition"]["name"], final=r["hashes"]["final"], stepper=r["stepper"],
                            **{k: r[k] for k in ("delivered_with_touch", "delivered", "strict", "cause", "events")}, his=dict(hits=m["hits"], hit_count=m.get("hit_count"), date=m["observed"]["accident_s"], tip_N=m["observed"]["tip_N"],
                            deliberate=sum(z["deliberate"] for z in m["observed"]["touches"])), mine=z.report()))
    return dict(read=out)


FIRST = [("known", 74), ("known", 149), ("camera", 43), ("camera", 20), ("camera", 48), ("known", 123), ("known", 18), ("camera", 57), ("camera", 105), ("camera", 135), ("known", 121)]


def jobs():
    from .same import picked
    p = {(x["params"]["controller"], x["params"]["index"]): x["params"] for x in rows("base02").values()}
    top = max(runs("base03").items(), key=lambda z: max((h["peak_N"] for h in z[1]["metrics"].get("hits") or ()), default=0.))[0][:2]
    want = [*FIRST, *([top] * (top not in FIRST))] + [(x["controller"], x["index"]) for x in picked()[:12]]
    return [dict(jobs=[p[k] for k in want[n::8]]) for n in range(8)]


def show(names):
    base, new, got = runs("base02"), runs("base03"), []
    for n in names:
        for x in rows(n).values():
            got += x["record"]["read"] if x["status"] == "done" else print("NO RESULT", x["error"][-400:]) or []
    n, off = Counter(), []
    for g in got:
        k = g["controller"], g["index"], g["condition"]
        his, mine = g["his"], g["mine"]
        flip = lambda a, b: tuple(sorted((a, b)))
        p = sorted((flip(z["part"], z["thing"]), z["start"], z["end"], z["peak_N"]) for z in his["hits"])
        q = sorted((flip(*z["pair"]), z["start"], z["end"], z["peak"]) for z in mine["hits"])
        same = len(p) == len(q) == his["hit_count"] and all(a[0] == b[0] and all(abs(u - v) < .011 if i == 2 else abs(u - v) < 2e-5 for i, (u, v) in enumerate(zip(a[1:], b[1:]))) for a, b in zip(p, q))
        n["runs"] += 1
        n["every step read by me"] += mine["steps"] == mine["needed"]
        n["same final state as base02"] += g["final"] == base[k]["hashes"]["final"]
        n["with hits"] += bool(q)
        n["hits, mine"] += len(q)
        n["same list of hits"] += same
        n["with an accident"] += mine["date"] is not None
        n["same date"] += (mine["date"] is None) == (his["date"] is None) and (mine["date"] is None or abs(mine["date"] - his["date"]) < 1e-5)
        n["my headline equals"] += (base[k]["delivered_with_touch"] and not q) == g["delivered_with_touch"] == new[k]["delivered_with_touch"]
        n["delivered and strict as base02"] += (g["delivered"], g["strict"]) == (base[k]["delivered"], base[k]["strict"])
        n["pairs together over 10 N, none alone"] += mine["together_N"] > 10. and not q
        if not same or (mine["date"] or 0) and abs(mine["date"] - (his["date"] or 0)) >= 1e-5 or (mine["date"] is None) != (his["date"] is None):
            off.append((k, "date mine/his", mine["date"], his["date"], "hits", len(q), len(p), [z for z in q if z not in p][:3], [z for z in p if z not in q][:3]))
    print(dict(n))
    for z in off:
        print("  NOT EQUAL", z)
    for g in got:
        if g["delivered_with_touch"] and (g["mine"]["beside_N"] > 10. or g["mine"]["together_N"] > 0.):
            print("  headline kept:", g["controller"], g["index"], g["task"], g["condition"], "article on something but the support", g["mine"]["beside_N"], "N at", g["mine"]["beside_s"], "| forbidden pairs together", g["mine"]["together_N"])


if __name__ == "__main__":
    if sys.argv[1] == "jobs":
        for j in jobs():
            print(json.dumps(j))
    else:
        show(sys.argv[2:])
