"""An own judge of raw motion. It reads the files of check_judge/replay.py and the scene of the request, never the record's events or
verdict, and imports nothing from score/ or robot/. All runs are simulated.

    python check_judge/judge.py FOLDER            one JSON line per run on stdout

Rules, from CLAUDE.md ("right end state, no collision, no drop, no tip-over, with a deliberate touch allowed", 10 N limit) and from the
action definitions and gates of G7 in BENCHMARKS.md. Numbers those texts do not give are my choice and marked MINE.

right end state
  free article   origin within 25 mm of the goal in 3D, tilt at most 12 degrees, dishes within 10 degrees of the asked turn, at rest
                 (0.05 m/s), carried by its support for 250 of the last 300 ms, no part of the robot on it in the last 300 ms
  drawer, door   open by 120 mm / 24 degrees at the end, no part of the robot on it in the last 300 ms
  wipe           at least 120 mm of travel with 2 to 18 N on the worktop, never more than 30 N, and back at the start
  hand over      taken by one hand, both hold it at the same time in the air, and only the other hand sets it down
  carried        more than half of the way in the air (MINE); the bin with both hands
collision        a part of the robot on anything for 20 ms without a break of 5 ms, except wheels on the floor, fingers on the article
                 (on a drawer or door: on the handle) and the two fingers of one hand on each other. 20 ms: BENCHMARKS.md. Seen at
                 every physics step. A fingertip on the supporting surface counts unless the phase begins with "+feel"
pressing         a hand's fingertips on the supporting surface with more than 10 N at any physics step
drop             the article falls more than 10 mm after the last finger pair let go of it (MINE)
tip-over         the base leans by more than 3 degrees, or a wheel has no floor contact for 50 ms (MINE); the article leans over 45 (MINE)
"""
import json
from math import acos, atan2, cos, degrees, pi, sin
from pathlib import Path
import sys

import numpy as np

STATIC, ROBOT, ARTICLE = 0, 1, 2
MOVE = dict(cup=(-26, -149), mug=(-26, -149), spoon=(-26, -149), block=(-26, -149), bowl=(0, -202), plate=(0, -202), shelf=(-176, 0), bin=(-85, 0),
            sink=(0, -313), rack=(0, -313), scrubber=(0, 0), palmbrush=(0, 0))          # mm, BENCHMARKS.md "Action definitions"
TURN = dict(cup=.66, mug=.66, bowl=.66, plate=.66)
TIP = ("pad", "strip", "nose")
SURFACE = ("surface", "draining_board", "basin")


def lean(r):
    return degrees(acos(float(np.clip(r, -1., 1.))))


def spans(steps, gap):
    """[(first, last)] of a sorted list of step numbers, joined over breaks of at most gap steps"""
    if not len(steps):
        return []
    cut = np.flatnonzero(np.diff(steps) > gap)
    return list(zip(steps[np.r_[0, cut + 1]], steps[np.r_[cut, len(steps) - 1]]))


def corners(kind, size, aabb):
    """Points on the hull of a primitive in its own frame: enough for footprints."""
    a = np.linspace(0, 2 * pi, 24, endpoint=False)
    if kind == 5:       # cylinder
        ring = np.column_stack([size[0] * np.cos(a), size[0] * np.sin(a)])
        return np.vstack([np.column_stack([ring, np.full(24, s * size[1])]) for s in (-1, 1)])
    if kind == 3:       # capsule
        ring = np.column_stack([size[0] * np.cos(a), size[0] * np.sin(a)])
        return np.vstack([np.column_stack([ring, np.full(24, s * size[1])]) for s in (-1, 1)] + [[0, 0, size[1] + size[0]], [0, 0, -size[1] - size[0]]])
    if kind == 4:       # ellipsoid
        b = np.linspace(-pi / 2, pi / 2, 9)
        return np.array([[size[0] * cos(u) * cos(w), size[1] * sin(u) * cos(w), size[2] * sin(w)] for u in a for w in b])
    return aabb[:3] + aabb[3:] * (2 * np.indices((2, 2, 2)).reshape(3, -1).T - 1)


def turned(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def judge(z, task, room):
    names, owner, dt, every = [str(x) for x in z["names"]], z["owner"], float(z["dt"]), int(z["count"])
    word, phase, t = [str(x) for x in z["words"]], z["phase"], z["t"]
    p, R, n = z["item"][:, :3], z["item"][:, 3:].reshape(-1, 3, 3), len(t)
    furniture = task in ("drawer", "cupboard")
    tip = np.array([x[:1] in ("a", "b") and x[1:2] in ("l", "r") and x[2:] in TIP for x in names])
    hand = np.array(["ab".find(x[0]) if y else -1 for x, y in zip(names, tip)])
    side = np.array(["lr".find(x[1]) if y else -1 for x, y in zip(names, tip)])
    support = np.array([x in SURFACE for x in names])
    grip_part = np.array([owner[i] == ARTICLE and (not furniture or x == "bar" or x.startswith("post")) for i, x in enumerate(names)])
    out, why = {}, []

    # every tick: who holds the article, what carries it
    rows = z["ticks"].astype(float)
    tick, a, b = np.rint(rows[:, 0] / every).astype(int), rows[:, 1].astype(int), rows[:, 2].astype(int)
    swap = (owner[b] == ROBOT) & (owner[a] != ROBOT) | (owner[a] == STATIC) & (owner[b] == ARTICLE)
    a, b = np.where(swap, b, a), np.where(swap, a, b)       # robot first, then article, then room
    real = (rows[:, 4] < 0) | (rows[:, 3] > 0)
    fingers = np.zeros((n, 2, 2), bool)
    f = real & tip[a] & grip_part[b]
    fingers[tick[f], hand[a[f]], side[a[f]]] = True
    holds = fingers.all(axis=2)                             # both fingers of the hand
    robot_on = np.zeros(n, bool)
    robot_on[tick[real & (owner[a] == ROBOT) & (owner[b] == ARTICLE)]] = True
    load, other = np.zeros(n), np.zeros(n)
    on = real & (owner[a] == ARTICLE) & (owner[b] == STATIC)
    np.add.at(load, tick[on & support[b]], rows[on & support[b], 3])
    np.add.at(other, tick[on & ~support[b]], rows[on & ~support[b], 3])
    touching_room = np.zeros(n, bool)
    touching_room[tick[on]] = True
    last = t >= t[-1] + every * dt - .3 - 1e-9

    # --- end state ---------------------------------------------------------------------------
    out["held_at_end"] = bool(robot_on[last].any())
    if out["held_at_end"]:
        why.append("still on the article")
    if furniture:
        got = float(z["opening"][-1]) * (1000 if task == "drawer" else 180 / pi)
        out["open"] = round(got, 2)
        out["open_most"] = round(float(z["opening"].max()) * (1000 if task == "drawer" else 180 / pi), 2)
        if got < (120 if task == "drawer" else 24):
            why.append("not open")
    else:
        goal = p[0] + np.array([*(MOVE[task] if task in MOVE else (0, -2000 * p[0, 1])), 0.]) * 1e-3
        if task in ("sink", "rack"):
            goal[2] += room["lip"]
        off, end = p[-1] - goal, dict()
        yaw = atan2(R[-1][1, 0], R[-1][0, 0]) - atan2(R[0][1, 0], R[0][0, 0])
        turn = degrees(atan2(sin(yaw), cos(yaw)))
        out.update(off_mm=round(1000 * float(np.linalg.norm(off)), 2), off_xyz=np.round(1000 * off, 1).tolist(), tilt=round(lean(R[-1][2, 2]), 2), turned=round(turn, 1),
                   tilt_most=round(max(lean(x) for x in R[:, 2, 2]), 1), speed=round(float(np.linalg.norm(z["speed"][-1][:3])), 4),
                   crept_mm=round(1000 * float(np.linalg.norm(p[last] - p[-1], axis=1).max()), 2), supported_ms=round(1000 * float((load[last] > .05).sum() * every * dt)),
                   scorer_goal_gap_mm=round(1000 * float(np.linalg.norm(goal - z["goal_scorer"])), 2))
        if out["off_mm"] > 25:
            why.append("wrong place")
        if out["tilt"] > 12:
            why.append("not upright")
        if task in TURN:
            miss = degrees(abs(atan2(sin(yaw - TURN[task]), cos(yaw - TURN[task]))))
            out["turn_off"] = round(miss, 2)
            if miss > 10:
                why.append("wrong heading")
        if out["speed"] > .05 or out["supported_ms"] < 250:
            why.append("not at rest on its support")

        # --- the way there: carried, not pushed ---------------------------------------------
        step = np.linalg.norm(np.diff(p[:, :2], axis=0), axis=1)
        air = ~touching_room & (load <= 0)
        flown = holds.any(axis=1) & air
        out.update(way_mm=round(1000 * float(step.sum())), way_in_air=round(float(step[flown[1:]].sum() / max(1e-9, step.sum())), 3), high_mm=round(1000 * float((p[:, 2] - p[0, 2]).max()), 1),
                   air_s=round(float(flown.sum() * every * dt), 2))
        first = int(np.argmax(holds.any(axis=1))) if holds.any() else n - 1
        out["shoved_before_hold_mm"] = round(1000 * float(np.linalg.norm(p[first, :2] - p[0, :2])), 1)
        up = int(np.argmax(flown)) if flown.any() else n - 1
        out["dragged_before_lift_mm"] = round(1000 * float(np.linalg.norm(p[up, :2] - p[0, :2])), 1)
        if task in ("scrubber", "palmbrush"):
            rub = holds.any(axis=1) & (load >= 2) & (load <= 18)
            out.update(wiped_mm=round(1000 * float(step[rub[1:] & rub[:-1]].sum())), wipe_peak_N=round(float(load[holds.any(axis=1)].max(initial=0)), 1))
            if out["wiped_mm"] < 120 or out["wipe_peak_N"] > 30:
                why.append("wipe too short or too hard")
        elif out["way_in_air"] <= .5 or out["air_s"] < .05:
            why.append("pushed, not carried")
        if task == "handoff":
            both = holds.all(axis=1) & air
            firsts = [int(np.argmax(holds[:, k])) if holds[:, k].any() else n for k in (0, 1)]
            giver = int(np.argmin(firsts))
            lastly = [int(n - 1 - np.argmax(holds[::-1, k])) if holds[:, k].any() else -1 for k in (0, 1)]
            out.update(shared_s=round(float(both.sum() * every * dt), 2), giver="ab"[giver], landed_between=bool(touching_room[firsts[1 - giver]:lastly[giver] + 1].any()) if max(firsts) < n else None)
            if not both.any() or lastly[1 - giver] <= lastly[giver] or out["landed_between"]:
                why.append("not handed over in the air")
        if task == "bin" and not (holds.all(axis=1) & air).sum() > .5 * flown.sum():
            why.append("not lifted with both hands")

        # --- drop ----------------------------------------------------------------------------
        fall, i, any_hold = 0., 0, holds.any(axis=1)
        when = None
        for i in np.flatnonzero(any_hold[:-1] & ~any_hold[1:]):         # a finger pair let go here
            j = i + 1
            while j < n and not any_hold[j]:
                j += 1
            h = float(p[i, 2] - p[i + 1:j, 2].min())
            if h > fall:
                fall, when = h, float(t[i])
        out.update(fell_mm=round(1000 * fall, 1), fell_at=when)
        if fall > .010:
            why.append("dropped")
        if out["tilt_most"] > 45:
            why.append("article tipped over")
        # how hard it was set down: the first support contact after the last flight
        weight = 9.81 * float(z["mass"])
        out.update(weight_N=round(weight, 2), load_peak_N=round(float(load[t > .3].max(initial=0)), 1), leans_on=sorted({names[k] for k in b[on & ~support[b] & (tick == n - 1)]}))
        # footprint on the support at the end: the article's lowest points against the edges of what carries it
        pts = []
        for i in np.flatnonzero(owner == ARTICLE):
            if str(z["body"][i]) != "article":
                continue                                                # the brush's tufts slide; its stock is as wide
            local = corners(int(z["type"][i]), z["size"][i], z["aabb"][i]) @ turned(z["geom_quat"][i]).T + z["geom_pos"][i]
            pts.append(local @ R[-1].T + p[-1])
        pts = np.vstack(pts)
        low = pts[pts[:, 2] < pts[:, 2].min() + .006]
        com = R[-1] @ z["com"] + p[-1]
        edge = []
        for i in np.flatnonzero(support):
            k = int(np.flatnonzero(z["still"] == i)[0])
            c, h = z["still_pos"][k], z["size"][i]
            if abs(c[2] + h[2] - pts[:, 2].min()) < (.05 if task == "palmbrush" else .012):      # the brush stands on its tufts, below its stock
                inside = lambda q: float(np.minimum(h[:2] - np.abs(q[..., :2] - c[:2]), 1e9).min())
                edge.append((inside(low), inside(com[None]), names[i]))
        if edge:
            out.update(foot_inside_mm=round(1000 * max(e[0] for e in edge), 1), com_inside_mm=round(1000 * max(e[1] for e in edge), 1), stands_on=max(edge)[2])
        else:
            out.update(foot_inside_mm=None, com_inside_mm=None, stands_on=None)

    # --- contacts of the robot at every physics step -------------------------------------------
    rows = z["steps"].astype(float)
    s, a, b = np.rint(rows[:, 0]).astype(int), rows[:, 1].astype(int), rows[:, 2].astype(int)
    real = (rows[:, 4] < 0) | (rows[:, 3] > 0)
    swap = (owner[b] == ROBOT) & (owner[a] != ROBOT) | (owner[a] == STATIC) & (owner[b] == ARTICLE)
    a, b = np.where(swap, b, a), np.where(swap, a, b)
    feel = np.array([word[k].startswith("+feel") for k in phase])[np.minimum(s // every, n - 1)] if len(s) else np.zeros(0, bool)
    same_hand = tip[a] & tip[b] & (hand[a] == hand[b])
    press = tip[a] & support[b]
    bad = real & (owner[a] == ROBOT) & ~same_hand & ~(tip[a] & grip_part[b]) & ~(press & feel)
    order = np.argsort(s[bad], kind="stable")
    sb, fb = s[bad][order], rows[bad, 3][order]
    pair = [(names[i], names[j]) for i, j in zip(a[bad][order], b[bad][order])]
    hits = []
    for lo, hi in spans(np.unique(sb), every):
        i, j = np.searchsorted(sb, lo), np.searchsorted(sb, hi, "right")
        hits.append(dict(t=round(lo * dt, 4), ms=round(1000 * (hi - lo + 1) * dt, 2), peak_N=round(float(np.max(fb[i:j])), 1), pairs=sorted(set(pair[i:j]))[:6]))
    out["contacts"] = len(hits)
    out["hits"] = sorted(hits, key=lambda h: -h["ms"])[:4]
    bumps = [h for h in hits if h["ms"] >= 20]
    out["collision_at"] = min((h["t"] for h in bumps), default=None)
    if bumps:
        why.append("collision")
    worst = 0.
    for k in (0, 1):
        sel = real & press & (hand[a] == k)
        if sel.any():
            total = np.bincount(s[sel], weights=rows[sel, 3])
            worst = max(worst, float(total.max()))
    out["press_N"] = round(worst, 2)
    if worst > 10:
        why.append("pressed too hard")

    # --- the carried article against the room (not a rule of the score; reported) ----------------
    knock = real & (owner[a] == ARTICLE) & (owner[b] == STATIC) & ~support[b]
    begin = set(b[knock & (s < 40)])                                     # stands against it from the start
    moved = np.linalg.norm(p - p[0], axis=1) > .002
    knock &= moved[np.minimum(s // every, n - 1)] if len(s) else knock
    k_out = []
    for g in sorted(set(b[knock])):
        sel = np.unique(s[knock & (b == g)])
        z_ = spans(sel, every)
        k_out.append(dict(thing=names[g], ms=round(1000 * float(max(hi - lo + 1 for lo, hi in z_)) * dt, 1), peak_N=round(float(rows[knock & (b == g), 3].max()), 1), t=round(float(sel[0] * dt), 3), from_start=bool(g in begin)))
    out["article_hits"] = k_out

    # --- tip-over ------------------------------------------------------------------------------
    B = z["base"][:, 3:].reshape(-1, 3, 3)
    out["base_lean"] = round(max(lean(x) for x in B[:, :, 2] @ B[0][:, 2]), 2)
    rows = z["ticks"]
    off_floor = 0.
    for w in ("lefttire", "righttire", "caster"):
        i = names.index(w)
        got = np.zeros(n, bool)
        got[np.rint(rows[(rows[:, 1] == i) | (rows[:, 2] == i), 0] / every).astype(int)] = True
        gone = np.flatnonzero(~got & (t > .3))
        off_floor = max(off_floor, max((1000 * (hi - lo + 1) * every * dt for lo, hi in spans(gone, 1)), default=0.))
    out["wheel_off_ms"] = round(off_floor)
    if out["base_lean"] > 3 or off_floor >= 50:
        why.append("robot tipping")
    return dict(ok=not why, why=why, end_s=round(float(t[-1]), 3), **out)


def main():
    cases = json.load(open(Path(__file__).resolve().parents[1] / "score" / "scenes" / "dev150.json"))["cases"]
    for path in sorted(Path(sys.argv[1]).glob("*.npz")):
        controller, index, condition = path.stem.split("-")
        case = cases[int(index)]
        with np.load(path) as f:
            z = {k: f[k] for k in f.files}
        print(json.dumps(dict(run=path.stem, controller=controller, index=int(index), condition=condition, task=case["task"], cell=case["cell"], **judge(z, case["task"], case["room"]))), flush=True)


if __name__ == "__main__":
    main()
