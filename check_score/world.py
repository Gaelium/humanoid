"""Offset of the whole scene, hidden random streams and the request set, checked with own code.

    nice -n 10 python -m check_score.world offset [FIRST [LAST]]
    nice -n 10 python -m check_score.world streams BATCH [BATCH ...]
    nice -n 10 python -m check_score.world sets
"""
from collections import Counter
import copy
import hashlib
import json
from math import cos, pi, sin
from pathlib import Path
import sys

import numpy as np

from score import conditions, sets

RESULTS = Path(__file__).resolve().parents[2] / "simq" / "results"
NUMBERS = dict(none=(0, 0, 0, 0, 1.), tuned=(3, 2, 2, 0, .85), mid=(5, 3, 5, 15, .7), firstbuild=(10, 6, 5, 15, .7))    # owner's error test


def hidden(salt, name, index, stream):
    return int.from_bytes(hashlib.sha256(f"{salt}|{name}|{index}|{stream}".encode()).digest()[:4], "big")


def angle(seed):
    return float(np.random.default_rng([seed, 777]).uniform(0, 2 * pi))


def shift(seed, name):
    e, low = NUMBERS[name][:2]
    return np.array([e * cos(angle(seed)), e * sin(angle(seed)), low]) * 1e-3


def offset(first=0, last=150):
    import mujoco as mj
    from fable import hardware
    from fable.world import settings, stub_plan
    odd, partly, checked, contacts, worst = Counter(), {}, 0, 0, 0.
    for index in range(first, last):
        r = sets.request("dev150", index)
        case = dict(task=r["task"], design="outboard155", mode="M", seed=0)
        built = {}
        for name in ("none", "firstbuild"):
            e = conditions.Errors(conditions.CONDITIONS[name], hidden(sets.salt("dev150"), "dev150", index, "errors"))
            world = e.world(r["room"])
            with conditions.scene(e, r["room"], world):
                b, m, v, xml, _ = hardware.build(settings(case, world), stub_plan())
            built[name] = m, v
        (m, v), (n, w) = built["none"], built["firstbuild"]
        d = shift(e.seed, "firstbuild")
        base = m.body("base").id
        assert m.ngeom == n.ngeom and m.nbody == n.nbody
        for i in range(m.ngeom):
            name = m.geom(i).name
            assert name == n.geom(i).name
            robot = m.body_rootid[m.geom_bodyid[i]] == base
            move = w.geom_xpos[i] - v.geom_xpos[i]
            want = np.zeros(3) if robot or name == "floor" else d
            same_size = np.allclose(m.geom_size[i], n.geom_size[i], atol=1e-9)
            checked += 1
            if np.abs(move - want).max() > 2e-7 or not same_size:
                # A geom that stretches: which of its faces moved with the scene?
                ext = lambda M, V: (V.geom_xmat[i].reshape(3, 3), M.geom_aabb[i])
                def faces(M, V):
                    R, a = ext(M, V)
                    c, h = V.geom_xpos[i] + R @ a[:3], np.abs(R) @ a[3:]
                    return np.r_[c - h, c + h]
                f = faces(n, w) - faces(m, v)
                moved = "".join(k for k, x, y in zip(("x-", "y-", "z-", "x+", "y+", "z+"), f, np.r_[d, d]) if abs(x - y) > 2e-7)
                partly.setdefault((name, moved), []).append(index)
        # Position and height as the robot meets them: the free joint of the article, and what touches at the start.
        def touching(M, V):
            out = {}
            for (a, b), z in zip(V.contact.geom, V.contact.dist):
                key = tuple(sorted((M.geom(int(a)).name, M.geom(int(b)).name)))
                out.setdefault(key, []).append(float(z))
            return {k: sorted(x) for k, x in out.items()}
        p, q = touching(m, v), touching(n, w)
        contacts += len(p)
        if p.keys() != q.keys():
            odd["contact pairs differ"] += 1
            print("CONTACTS", index, r["task"], sorted(set(p) ^ set(q)))
        else:
            for k in p:
                if len(p[k]) != len(q[k]):
                    odd["number of contact points differs"] += 1
                    print("POINTS", index, r["task"], k, len(p[k]), len(q[k]))
                else:
                    worst = max(worst, max(abs(x - y) for x, y in zip(p[k], q[k])))
        robot_article = [k for k in q if any(x[:2] in ("al", "ar", "bl", "br") for x in k)]
        if robot_article:
            odd["hand touches something at the start"] += 1
        top = "surface" if "surface" in [m.geom(i).name for i in range(m.ngeom)] else "sill"
        lift = w.geom(top).xpos[2] - v.geom(top).xpos[2] if top == "surface" else w.body("article").xpos[2] - v.body("article").xpos[2]
        odd["support is higher, so the hands are lower than believed"] += abs(lift - .006) < 2e-7
        a = m.body("article").id
        assert np.abs(w.xpos[a] - v.xpos[a] - d).max() < 2e-7, (index, w.xpos[a] - v.xpos[a], d)
        assert np.allclose(m.body_mass, n.body_mass) and np.allclose(m.dof_frictionloss, n.dof_frictionloss)
    print(f"{last - first} requests, {checked} geoms compared; start contacts {contacts} pairs, largest change of a start distance {worst * 1e6:.3f} um")
    print("counts", dict(odd))
    for (name, moved), where in sorted(partly.items()):
        print(f"  not a pure shift: {name}, faces that did not follow the scene: {moved or 'none'}, in {len(where)} requests")


def streams(names):
    salt = sets.salt("dev150")
    used = {(i, s): hidden(salt, "dev150", i, s) for i in range(150) for s in ("errors", "robot", "readings", "camera")}
    print(len(used), "hidden seeds,", len(set(used.values())), "different;", "request seeds among them:",
          len(set(used.values()) & {c["seed"] for c in sets.read("dev150")["cases"]}))
    a = np.array([angle(used[i, "errors"]) for i in range(150)])
    print(f"directions of offset: mean vector length {abs(np.exp(1j * a).mean()):.3f} (uniform expects about {(pi / 4 / 150) ** .5:.3f}), "
          f"per quadrant {np.histogram(a, 4, (0, 2 * pi))[0].tolist()}")
    u = np.stack([np.random.default_rng([used[i, "errors"], 4242]).uniform(-1, 1, 12) for i in range(150)])
    print(f"joint-zero draws: largest correlation between two requests {np.abs(np.corrcoef(u) - np.eye(150)).max():.2f}, distinct rows {len(np.unique(u, axis=0))}")
    for i in range(150):
        for n in NUMBERS:
            e = conditions.Errors(conditions.CONDITIONS[n], conditions.hidden(salt, dict(set="dev150", index=i), "errors"))
            assert e.seed == used[i, "errors"] and np.allclose(e.shift, shift(e.seed, n), atol=1e-15), (i, n)
            assert np.allclose(e.zero, u[i] * NUMBERS[n][2] * 1e-3) and (e.play or 0.) == NUMBERS[n][3] * 1e-3
    print("direction, joint zeros and play agree with score.conditions in 150 requests x 4 conditions")
    from score.run import sha
    n = equal = 0
    rooms, starts = {}, {}
    for name in names:
        for line in (RESULTS / f"{name}.jsonl").read_text().splitlines():
            x = json.loads(line)
            for r in (x["record"] or {}).get("runs", ()):
                if not r["executed"] or r["condition"]["name"] not in NUMBERS:
                    continue
                i, c = r["request"]["index"], r["condition"]["name"]
                w = copy.deepcopy(sets.request("dev150", i)["room"])
                d = shift(used[i, "errors"], c)
                for k in ("x", "wall", "front"):
                    w[k] += d[0]
                w["y"] += d[1]
                w["z"] += d[2]
                w["mu"] *= NUMBERS[c][4]
                n += 1
                equal += sha(w) == r["hashes"]["true_room"]
                rooms.setdefault((i, c), set()).add(r["hashes"]["true_room"])
    print(f"true room rebuilt from my own numbers: {equal} of {n} runs have its hash; {sum(len(v) > 1 for v in rooms.values())} of {len(rooms)} (request, condition) pairs saw two rooms")


def content():
    cases = sets.read("dev150")["cases"]
    print(len(cases), "requests; per task", set(Counter(c["task"] for c in cases).values()), "unfamiliar per task",
          set(Counter(c["task"] for c in cases if c["cell"] in ("room", "both")).values()), "cells", dict(Counter(c["cell"] for c in cases)))
    strip = lambda c: json.dumps({k: v for k, v in c["room"].items() if k not in ("room_id", "item_id")}, sort_keys=True)
    print("different rooms", len({strip(c) for c in cases}), "different seeds", len({c["seed"] for c in cases}), "range", min(c["seed"] for c in cases), max(c["seed"] for c in cases))
    fields = Counter()
    for a in range(150):
        for b in range(a):
            p, q = cases[a]["room"], cases[b]["room"]
            if p["item"] == q["item"]:
                fields[sum(p.get(k) == q.get(k) for k in ("x", "y", "z", "wall", "front", "aisle", "drive", "yaw", "mu"))] += 1
    print("pairs of requests of one task by the number of equal continuous fields of 9:", dict(fields))
    from robot import home_holdout
    again = sum(home_holdout.unseen(c["task"], c["seed"], c["cell"]) == c["room"] for c in cases)
    print("rooms equal to what the public generator gives for their seed:", again)
    fixed = [k for k in cases[0]["room"] if len({json.dumps(c["room"].get(k)) for c in cases}) == 1]
    print("fields that never vary:", {k: cases[0]["room"][k] for k in fixed})
    print("wall by cell:", {c: sorted({round(x["room"]["wall"], 3) for x in cases if x["cell"] == c})[:6] for c in ("same", "item", "room", "both")})


if __name__ == "__main__":
    do, *rest = sys.argv[1:]
    dict(offset=lambda: offset(*map(int, rest)), streams=lambda: streams(rest), sets=content)[do]()
