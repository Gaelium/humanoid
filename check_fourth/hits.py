"""Fourth check: my own count of contacts that the 20 ms rule leaves out. Simulated runs only.

    python -m check_fourth.hits jobs > jobs.jsonl        entry check_fourth.hits:many
    python -m check_fourth.hits show BATCH [...]         against base02 and against the writer's batch pkg2-r4graze

Nothing of score/grazes.py is used. The contacts are read after every single physics step by a wrapper round the compiled stepper, not by an
observer, so the first step of a tick and the others are treated alike and G7Robot's "near" plays no part. What is forbidden is my own rule
from names and bodies, not task.allowed; the record says beside it what task.allowed holds, so that the two can be compared.
"""
import json
import sys
from unittest.mock import patch

import mujoco as mj
import numpy as np

SEED = 4004
ALL = ["none", "tuned", "mid", "firstbuild"]
TIP = ("pad", "strip", "nose")
SURFACE = ("surface", "draining_board", "basin")
BREAK = .02         # s without a contact between the two that ends a hit
MADE = []


class Seen:
    """The compiled stepper, one step at a time, with a look at all contacts after each."""

    def __init__(self, robot):
        from rig import kernel
        self.inner, self.r, self.steps, self.hits, self.live, self.ticks = kernel.CStepper(robot), robot, 0, [], {}, []
        self.setup = False
        MADE.append(self)

    @property
    def name(self):
        return self.inner.name

    def block(self, i, n):
        for j in range(i, i + n):
            self.inner.block(j, 1)
            self.look(j)

    def begin(self):
        m, r = self.r.m, self.r
        root, robot, item = m.body_rootid[m.geom_bodyid], m.body("base").id, m.body("article").id
        self.names = [m.geom(i).name for i in range(m.ngeom)]
        self.owner = np.where(root == robot, 1, np.where(root == item, 2, 0))
        self.finger = np.array([n[:1] in ("a", "b") and n[1:2] in ("l", "r") and n[2:] in TIP for n in self.names])
        wheel = np.array([n in ("lefttire", "righttire", "caster") for n in self.names])
        floor = np.array([n == "floor" for n in self.names])
        robot = self.owner == 1
        near = robot[:, None] & ~robot[None, :]
        # mine: anything of the robot on anything else or on itself, but a finger on the article and a wheel on the floor
        self.look_at = (robot[:, None] | robot[None, :]) & ~(wheel[:, None] & floor[None, :]) & ~(floor[:, None] & wheel[None, :])
        self.look_at &= ~(self.finger[:, None] & (self.owner == 2)[None, :]) & ~((self.owner == 2)[:, None] & self.finger[None, :])
        self.gripped = [n for n, o in zip(self.names, self.owner) if o == 2]
        self.w = np.zeros(6)
        self.setup = True

    def look(self, j):
        if not self.setup:
            self.begin()
        v, r = self.r.v, self.r
        self.steps += 1
        g = v.contact.geom
        if not len(g):
            return
        hit = np.flatnonzero(self.look_at[g[:, 0], g[:, 1]])
        # a drawer or a door: its front is the article too, only its handle may be held
        if r.task.furniture:
            f = self.finger[g] .any(axis=1) & (self.owner[g] == 2).any(axis=1)
            hit = np.union1d(hit, [k for k in np.flatnonzero(f) if not any(int(x) in r.task.handle for x in g[k])]).astype(int)
        if not len(hit):
            return
        force, points = {}, {}
        for k in hit:
            a, b = map(int, g[k])
            if self.owner[b] == 1 and self.owner[a] != 1:
                a, b = b, a
            mj.mj_contactForce(r.m, v, int(k), self.w)
            force[a, b] = force.get((a, b), 0.) + max(0., float(self.w[0]))
            points[a, b] = max(points.get((a, b), 0.), float(self.w[0]))
        t, look = j * r.dt, j % r.count == 0
        if look:
            self.ticks.append(j // r.count)
        for k, f in force.items():
            z = self.live.get(k)
            if z is None or t - z["end"] > BREAK + 1e-9:
                z = self.live[k] = dict(a=self.names[k[0]], b=self.names[k[1]], start=t, end=t, near_steps=0, steps=0, peak=0., point=0., Ns=0., looks=[], finger=bool(self.finger[k[0]]), on=("room", "robot", "article")[self.owner[k[1]]])
                self.hits.append(z)
            z["end"] = t
            z["near_steps"] += 1
            z["steps"] += f > 0.
            z["peak"], z["point"], z["Ns"] = max(z["peak"], f), max(z["point"], points[k]), z["Ns"] + f * r.dt
            if look:
                z["looks"].append(j // r.count)

    def report(self):
        """counted: one of its looks lies in four looks in a row that all saw a forbidden contact, whatever it was."""
        ticks, long, row = sorted(set(self.ticks)), set(), []
        for n in ticks:
            row = row + [n] if row and n == row[-1] + 1 else [n]
            if len(row) >= 4:
                long.update(row)
        first = min(long, default=None)
        out = [dict(z, start=round(z["start"], 5), end=round(z["end"], 5), peak=round(z["peak"], 2), point=round(z["point"], 2), Ns=round(z["Ns"], 4), looks=len(z["looks"]), seen=z["looks"][:12], counted=bool(long & set(z["looks"])))
               for z in self.hits]
        out.sort(key=lambda z: -z["peak"])
        kept = [z for z in out if not z["counted"]][:60] + [z for z in out if z["counted"]][:20]
        return dict(steps=self.steps, dt=self.r.dt, every=self.r.count, number=len(out), uncounted=sum(not z["counted"] for z in out), collision=None if first is None else round(first * self.r.count * self.r.dt, 4), hits=kept)


def many(p):
    from rig import g7
    from score import run
    out = []
    for x in p["jobs"]:
        MADE.clear()
        with patch.dict(g7.STEPPERS, c=Seen):
            rows = run.one(x)["runs"]
        moved = [z for z in MADE if z.steps]
        for r, z in zip(sorted((r for r in rows if r["executed"]), key=lambda r: r["metrics"]["order"]), moved, strict=True):
            assert z.names is not None and z.r.metrics["final_sha256"] == r["hashes"]["final"]
            out.append(dict(controller=r["controller"], index=r["request"]["index"], task=r["request"]["task"], familiar=r["request"]["familiar"], condition=r["condition"]["name"], final=r["hashes"]["final"],
                            stepper=r["stepper"], touch=r["delivered_with_touch"], delivered=r["delivered"], strict=r["strict"], cause=r["cause"], collision_s=r["event_s"].get("collision"),
                            accident_s=(r["metrics"].get("observed") or {}).get("accident_s"), tip_N=(r["metrics"].get("observed") or {}).get("tip_N"), **z.report()))
    return dict(hits=out)


def jobs(parts=20):
    """60 random jobs of base02 that moved, and with them the two and the one that the writer names."""
    from simq import store
    ran = sorted({(r["controller"], r["request"]["index"]) for x in store.results("base02") for r in x["record"]["runs"] if r["executed"]})
    rng = np.random.default_rng(SEED)
    named = [("known", 149), ("known", 74), ("known", 55)]
    pick = [ran[k] for k in rng.permutation(len(ran)) if ran[k] not in named][:60]
    todo = [dict(set="dev150", index=i, controller=who, conditions=ALL) for who, i in pick]
    out = [dict(jobs=todo[k::parts]) for k in range(parts)]
    for k, (who, i) in enumerate(named):
        out[k]["jobs"].append(dict(set="dev150", index=i, controller=who, conditions=ALL))
    return out


def show(names):
    from collections import Counter
    from simq import store
    base = {(r["controller"], r["request"]["index"], r["condition"]["name"]): r for x in store.results("base02") for r in x["record"]["runs"]}
    his = {(r["controller"], r["index"], r["condition"]): r for x in store.results("pkg2-r4graze") for r in x["record"]["grazes"]}
    mine = {(r["controller"], r["index"], r["condition"]): r for n in names for x in store.results(n) if x["status"] == "done" for r in x["record"]["hits"]}
    named = {("known", 149), ("known", 74), ("known", 55)}
    good = {k for k, r in mine.items() if r["touch"]}
    print(len(mine), "runs of", len({k[:2] for k in mine}), "jobs of base02,", len(good), "delivered,", sum(k[:2] not in named for k in good), "of them from the random draw; strict", sum(mine[k]["strict"] for k in good))
    print("same final state and verdict as base02 in", sum(r["final"] == base[k]["hashes"]["final"] and r["touch"] == base[k]["delivered_with_touch"] and r["strict"] == base[k]["strict"] for k, r in mine.items()), "; steppers", dict(Counter(r["stepper"] for r in mine.values())), "; steps", sum(r["steps"] for r in mine.values()))
    # my rule for "forbidden" and my four looks in a row against the monitor's event
    print("my own collision (yes/no, time) against the event of the record:", dict(Counter((r["collision"] is not None, r["collision_s"] is not None) for r in mine.values())), "; times apart by more than 6 ms:",
          [(k, r["collision"], r["collision_s"]) for k, r in mine.items() if r["collision"] is not None and r["collision_s"] is not None and abs(r["collision"] - r["collision_s"]) > .0061][:5])
    print("same kinds of pairs seen on delivered runs:", dict(Counter((z["a"][1:], z["b"], z["on"]) for k in good for z in mine[k]["hits"])))
    for on in ("room", "article", "robot"):
        for finger in (False, True):
            left = {k: [z for z in r["hits"] if z["on"] == on and z["finger"] == finger and not z["counted"] and z["steps"]] for k, r in mine.items()}
            some = [k for k, z in left.items() if z]
            print(f"uncounted, {'finger' if finger else 'arm or hand'} on {on}: {len(some)} runs, delivered {sorted(k for k in some if k in good)}, above 10 N {sum(any(z['peak'] > 10 for z in left[k]) for k in some)}")
    clean = [k for k in good if not any(z["steps"] for z in mine[k]["hits"])]
    print("delivered runs without a single forbidden contact at any physics step:", len(clean), "of", len(good))
    # against his list, run by run: contacts with something of the room by anything but a fingertip on the table
    def key(z, his):
        return (z["part"], z["thing"]) if his else (z["a"], z["b"])
    worse = []
    for k, r in mine.items():
        a = sorted((*key(z, True), z["start"], z["end"], z["peak_N"], z["counted"]) for z in his[k]["kept"] if not z["counted"] and z["kind"] == "room")
        b = sorted((*key(z, False), z["start"], z["end"], z["peak"], z["counted"]) for z in r["hits"] if not z["counted"] and z["on"] == "room" and not (z["finger"] and z["b"] in SURFACE))
        a, b = ([(x[0].replace("strip", "pad").replace("nose", "pad"), *x[1:]) for x in y] for y in (a, b))
        if len(a) != len(b) or any(x[:2] != y[:2] or abs(x[2] - y[2]) > 1e-3 or abs(x[3] - y[3]) > 1e-3 or abs(x[4] - y[4]) > .05 for x, y in zip(a, b)):
            worse.append((k, len(a), len(b), a[:3], b[:3]))
    print("uncounted contact with the room, his list against mine: equal in", len(mine) - len(worse), "of", len(mine))
    for x in worse[:12]:
        print("   ", x)
    print("runs with an uncounted contact of arm or hand on the room: his", sum(any(z["kind"] == "room" and not z["counted"] for z in his[k]["kept"]) for k in mine), "mine", sum(any(z["on"] == "room" and not z["counted"] and not (z["finger"] and z["b"] in SURFACE) for z in r["hits"]) for r in mine.values()))
    for k in sorted(k for k in mine if k[:2] in named and k[2] == "firstbuild"):
        print(k, "delivered" if mine[k]["touch"] else "not delivered", "strict" if mine[k]["strict"] else "", "event", mine[k]["collision_s"], "mine", mine[k]["collision"])
        for z in sorted(mine[k]["hits"], key=lambda z: z["start"])[:5]:
            print("     ", {f: z[f] for f in ("a", "b", "start", "end", "steps", "peak", "point", "Ns", "looks", "seen", "counted")})


if __name__ == "__main__":
    if sys.argv[1] == "show":
        show(sys.argv[2:])
    elif sys.argv[1] == "jobs":
        for j in jobs():
            print(json.dumps(j))
