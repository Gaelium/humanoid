"""How many requests could the arms of XLeRobot do at all? Counted without our planner and without our arm solver.

    python -m bodies.ceiling                               dev150, the common hand, our stops of the base
    python -m bodies.ceiling --hand light --place free     the weight of the makers' jaw, any one stop of the cart beside the furniture
    python -m bodies.ceiling --save                        all four, into data/xlerobot_ceiling.json (about 8 minutes, one core)

40 million random joint angles go through the flat chain of the arm (two links, a hand, one pan axis; lengths and ranges from data/bodies.json,
masses from the compiled model). Every angle is filed under the tilt of the hand and the place it reaches, in cells of 5 mm. A request is then
looked up, not solved: the article where it stands and where it has to go, or five points of a bar that is pulled open. Each count asks for
what the one before it asks, and for more:

    place       each point alone is within reach, with the hand at any angle
    upright     both ends with one and the same tilt of the hand, so that the article stays upright
    heading     the pan and roll joints also give the turn that the request asks for, within the tolerances of the scorer
    2.942 ...   gravity asks no joint for more than that torque in N m: stall, what our model allows, what the servo is rated for
    clear       and some such posture touches nothing at either end, on MuJoCo's shapes. The torque stands beside it, "any" for no limit

What it doesn't ask: a way into the grasp, a way between the two ends, the lift, a carry with two hands. And it asks for one thing more than the task
does: both ends are reached from ONE stop of the cart, as our planner has it on every body. So a count is about the most that a planner could plan which
doesn't drive between picking and placing, not what one will. Where the last count here is 97 of 150 (common hand, any one stop, any torque), a
separate reader's own count with the cart free to drive in between came to 107. It is an estimate and no proof: cells are 5 mm and 7.5 degrees wide,
and an article thinner than that can be missed. No spoon is in the last counts, though our planner plans two of them, and none is in the 107; with the
8 spoons whose places are in reach that makes about 115. All of these are under the 130 that the rule asks for without errors. Standing still on
paper, nothing here ran.
"""
import argparse
import json
from collections import Counter
from math import atan2, cos, hypot, pi, radians, sin
import re

import numpy as np

import bodies
from bodies import model

BODIES = dict(common="xlerobot", light="xlerobot_light")
PLACES = ("planner", "free")
CELL, TILTS = .005, 48                      # m, and equal parts of a full turn
LOW, HIGH = (-.50, -.56), (.52, .56)        # m, distance from the pan axis and height over the shoulder
DRAWS = 40_000_000
NOSE = .018                                 # m that the fingers may hold the article beyond the middle of the pads
TORQUES = 2.942, 1.8, .981                  # N m: stall, the model, rated
SLIP = .020                                 # m that a goal may be missed by, as skills.SHIFT
TURN = .66                                  # rad that a cup, mug, bowl or plate has to be turned by
G = 9.81
MEASURES = "far_m", "least_Nm"              # beside the counts: the farther of the places from the pan axis at the best stop, and the least torque of any posture
number = lambda key: model.number("xlerobot", key)


def chain(q, hand):
    """(distance from the pan axis, height over the shoulder, tilt) of a point ``hand`` m out on the hand. q: shoulder, elbow, wrist, down is positive."""
    a = -np.cumsum(np.asarray(q, dtype=float), axis=-1)
    out = np.array([number("upper_m"), number("fore_m"), hand])
    return number("step_m") + np.cos(a) @ out, np.sin(a) @ out, -a[..., 2]


def torque(q, hand, weights, load):
    """Largest static torque of the three pitch joints. ``weights``: (kg, m from its joint) of upper arm, forearm, wrist and hand."""
    a = -np.cumsum(np.asarray(q, dtype=float), axis=-1)
    level = np.cos(a)
    upper, fore, wrist, own = weights
    third = level[..., 2] * (wrist[0] * wrist[1] + own[0] * own[1] + load * hand)
    out = wrist[0] + own[0] + load
    second = third + level[..., 1] * (out * number("fore_m") + fore[0] * fore[1])
    first = second + level[..., 0] * ((out + fore[0]) * number("upper_m") + upper[0] * upper[1])
    return G * np.abs(np.stack([first, second, third])).max(axis=0)


class Book:
    """A set of joint angles for each side of the elbow, tilt and place, or nan."""

    def __init__(self, hand, draws=DRAWS, seed=1):
        self.hand, rng = hand, np.random.default_rng(seed)
        ranges = np.array([number(k) for k in ("shoulder_range", "elbow_range", "wrist_range")])
        self.size = tuple(int(round((h - l) / CELL)) for l, h in zip(LOW, HIGH))
        self.q = np.full((2, TILTS, *self.size, 3), np.nan, np.float32)
        part = min(draws, 4_000_000)
        for _ in range(draws // part):
            q = rng.uniform(ranges[:, 0], ranges[:, 1], (part, 3))
            r, z, tilt = chain(q, hand)
            i, j = ((np.array([r, z]).T - LOW) / CELL).astype(int).T
            p = (tilt / (2. * pi) % 1. * TILTS).astype(int) % TILTS
            ok = (r > LOW[0]) & (i < self.size[0]) & (z > LOW[1]) & (j < self.size[1])
            self.q[(q[ok, 1] > 0).astype(int), p[ok], i[ok], j[ok]] = q[ok]

    def at(self, r, z):
        i, j = int((r - LOW[0]) / CELL), int((z - LOW[1]) / CELL)
        inside = r > LOW[0] and z > LOW[1] and i < self.size[0] and j < self.size[1]
        return self.q[:, :, i, j] if inside else np.full((2, TILTS, 3), np.nan, np.float32)


def points(d):
    """([ways, each a list of (x, y, z) that one hand must reach], [heights on the article], kg to carry), x from the middle of the asked stop."""
    from robot import home_motion as motion
    k, at, (a, _, h, kg) = d["item"], np.array([d["x"], d["y"], d["z"]]), d["dims"]
    if k == "drawer":
        return [[at - (s, 0., 0.) for s in np.linspace(0., .12, 5)]], [0.], 0.
    if k == "cupboard":                                 # the hinge from the bar, fable/skills_furniture.py
        hinge, arm = at + (.064, -.312, 0.), np.array([-.064, .312])
        turn = lambda t: np.array([cos(t) * arm[0] - sin(t) * arm[1], sin(t) * arm[0] + cos(t) * arm[1], 0.])
        return [[hinge + turn(t) for t in np.linspace(0., radians(24.), 5)]], [0.], 0.
    heights = np.unique(np.round(np.linspace(min(.012, .5 * h), max(h - .008, .5 * h), 6), 4))
    if k == "handoff":                                  # one arm takes it, the other sets it down
        return [[at], [at * (1., -1., 1.)]], heights, kg
    goal = np.array(motion.destination(d)[0], dtype=float)
    if k in ("bowl", "plate", "bin"):                   # two hands on the rim: the near one is asked for, the easier half
        rim = np.array([.5 * a - .004, 0., 0.])
        return [[at - rim, goal - rim]], [h], .5 * kg
    if k == "spoon":
        along = np.array([cos(d["yaw"]), sin(d["yaw"]), 0.])
        return [[at + s * a * along, goal + s * a * along] for s in (-.2, -.05, .1)], [.004], kg
    return [[at, at if k in ("scrubber", "palmbrush") else goal]], heights, kg


def stops(d, place):
    """(forward, sideways, turn) of the base from the asked stop. planner: the 12 on our straight line. free: up to 5 mm from the furniture,
    30 cm to either side and turned by up to 45 degrees, which our planner never does on any body."""
    from robot import home_domain as domain
    if place == "planner":
        return [(x, 0., 0.) for x in np.linspace(domain.offsets(d)[1], -.14, 12)]
    face = d["x"] - .02 if d["item"] in ("drawer", "cupboard") else d["front"]
    out = []
    for turn in np.radians([0, -15, 15, -30, 30, -45, 45]):
        front = abs(cos(turn)) * .245 + abs(sin(turn)) * .20
        out += [(face - front - .005 - back, y, turn) for y in np.arange(-.30, .31, .05) for back in (0., .05, .10, .15)]
    return out


def weights(w):
    """(kg, m from its joint) of the parts of arm a, and the m from the wrist joint to the middle of the pads, off the compiled model."""
    w.set(np.zeros(6), w.stow["b"], (0., 0., 0.))
    m, v = w.m, w.v
    parts = [(float(m.body_mass[m.body(b).id]), float(v.xipos[m.body(b).id][0] - v.xanchor[m.joint(j).id][0]))
             for b, j in (("aupper", "apitch1"), ("afore", "apitch2"), ("aturret", "apitch3"))]
    hand = [m.body("a" + b).id for b in ("wrist", "rotor", "lfinger", "rfinger")]
    axis, kg = v.xanchor[m.joint("apitch3").id][0], m.body_mass[hand]
    return [*parts, (float(kg.sum()), float(kg @ v.xipos[hand, 0] / kg.sum() - axis))], float(w.tcp("a")[0][0] - axis)


def turns(d, pan, base):
    """Which tilts of the hand allow the heading that the request asks for. A hand within 12 degrees of straight down can roll to any."""
    k, tilt = d["item"], (np.arange(TILTS) + .5) / TILTS * 2. * pi
    down = np.abs(np.sin(tilt)) > cos(radians(12.))
    if k in ("cup", "mug", "bowl", "plate"):            # the pan alone turns any other hand; the scorer allows 10 degrees
        return down | (abs((pan[-1] - pan[0] - TURN + pi) % (2. * pi) - pi) < radians(10.))
    if k == "drawer":
        return np.full(TILTS, max(abs(p + base) for p in pan) < .5)
    if k in ("spoon", "block", "scrubber"):             # flat sides
        half = .25 * pi if k == "block" else .5 * pi
        return down | (abs((d["yaw"] - pan[0] - base + half) % (2. * half) - half) < .17)
    return np.ones(TILTS, bool)


def study(d, w, books, parts, place, tries=600, seed=0):
    """{count: yes or no} for one request, and the two MEASURES."""
    ways, heights, load = points(d)
    away = [np.inf, np.inf]
    got, held, rng, pair = Counter(), {}, np.random.default_rng(seed), d["item"] == "handoff"
    x0 = float(w.arms["a"].x0)
    top = number("pan_z_m") + number("rise_m")
    for x, y, turn in stops(d, place):
        for n, way in enumerate(ways):
            for side in ((1, -1)[n],) if pair else (1, -1):
                half = side * number("pan_half_m")
                px, py = x + cos(turn) * x0 - sin(turn) * half, y + sin(turn) * x0 + cos(turn) * half
                pan = [atan2(p[1] - py, p[0] - px) - turn for p in way]
                far = [hypot(p[0] - px, p[1] - py) for p in way]
                away[n if pair else 0] = min(away[n if pair else 0], max(far))
                for book in books:
                    for h in heights:
                        near = [max(r - SLIP, 0.) if len(way) == 2 and i else r for i, r in enumerate(far)]
                        if all(not np.isnan(book.at(r, p[2] + h - top)[..., 0]).all() for r, p in zip(near, way)):
                            got[n, "place"] = 1
                        cells = [book.at(r, p[2] + h - top) for r, p in zip(far, way)]
                        there = np.stack([~np.isnan(c[..., 0]) for c in cells])         # point, elbow, tilt
                        same = there.any(axis=1).all(axis=0)
                        if not same.any():
                            continue
                        got[n, "upright"] = 1
                        for t in np.flatnonzero(same & turns(d, pan, turn)):
                            got[n, "heading"] = 1
                            sets = [[cells[i][e, t] for e in (1, 0) if there[i, e, t]] for i in range(len(way))]
                            need = [[float(torque(q, book.hand, parts, load)) for q in s] for s in sets]
                            held.setdefault(n, []).append((max(map(min, need)), (x, y, turn), side, pan, sets, need))
    for n, found in held.items():
        found.sort(key=lambda c: c[0])
        for cap in TORQUES:
            got[n, str(cap)] = int(found[0][0] <= cap)
        half = tries // 2
        for need, stop, side, pan, sets, each in found[:half] + [found[i] for i in rng.permutation(len(found))[:half]]:
            level = next((str(c) for c in sorted(TORQUES) if need <= c), "any")
            if got[n, "clear " + level] or not all(clear(d, w, stop, side, p, s, i / (len(sets) - 1 or 1), [q <= max(1.05 * need, .1) for q in e])
                                                   for i, (p, s, e) in enumerate(zip(pan, sets, each))):
                continue
            for cap in ("any", *TORQUES):
                if cap == "any" or need <= cap:
                    got[n, f"clear {cap}"] = 1
    hands = range(2) if pair else (None,)
    done = lambda what: all(got[n, what] for n in hands) if pair else any(got[n, what] for n in range(len(ways)))
    least = [min((c[0] for c in found), default=None) for n, found in sorted(held.items())]
    measures = max(away[:1 + pair]), None if len(least) < 1 + pair else max(least) if pair else min(least)
    return {**dict(zip(MEASURES, measures)), **{k: bool(done(k)) for k in ("place", "upright", "heading", *map(str, TORQUES), "clear any", *(f"clear {c}" for c in TORQUES))}}


def clear(d, w, stop, side, pan, sets, share, light):
    """One of the joint sets at this point, with the hand rolled either way, touches nothing but what it holds."""
    furniture = d["item"] in ("drawer", "cupboard")
    opening = share * (.12 if d["item"] == "drawer" else radians(24.)) if furniture else None
    for q in (q for q, ok in zip(sets, light) if ok):
        for roll in (0., .5 * pi):
            both = [w.stow["a"], w.stow["b"]]
            both[side < 0] = np.r_[0., pan, q, roll]
            w.set(*both, (d["drive"] + stop[0], *stop[1:]), (.092, .092), opening=opening)
            room, own, _, _ = w.clearance(held="b" if side < 0 else "a", ignore_article=not furniture)
            if room > 0. and own > 0.:
                return True
    return False


def count(hand="common", place="planner", requests=range(150), draws=DRAWS):
    """One row per request of dev150."""
    from fable import world
    from score import controllers, sets
    rows, books = [], None
    with bodies.using(BODIES[hand]):
        for index in requests:
            r = sets.request("dev150", index)
            w = world.World(world.settings(controllers.brief(r, bodies.settings(BODIES[hand])), r["room"]))
            if books is None:
                parts, reach = weights(w)
                books = [Book(reach + more, draws) for more in (0., NOSE)]
            rows.append(dict(index=index, task=r["task"], familiar=r["familiar"], **study(r["room"], w, books, parts, place)))
    return rows


def summary(rows):
    keys = [k for k in rows[0] if k not in ("index", "task", "familiar", *MEASURES)]
    return dict(asked=len(rows), counts={k: sum(r[k] for r in rows) for k in keys}, familiar={k: sum(r[k] for r in rows if r["familiar"]) for k in keys},
                tasks={k: dict(Counter(r["task"] for r in rows if r[k])) for k in keys})


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--hand", choices=BODIES, default="common")
    ap.add_argument("--place", choices=PLACES, default="planner")
    ap.add_argument("--save", action="store_true")
    a = ap.parse_args()
    if not a.save:
        print(json.dumps(summary(count(a.hand, a.place)), indent=1))
        return
    out = {}
    for hand in BODIES:
        for place in PLACES:
            rows = count(hand, place)
            z = out[f"{hand}/{place}"] = summary(rows)
            z["rows"] = [[r["index"], *(int(r[k]) for k in z["counts"]), *(None if r[k] is None else round(r[k], 3) for k in MEASURES)] for r in rows]
            print(hand, place, z["counts"], flush=True)
    text = json.dumps(dict(about="python -m bodies.ceiling --save. dev150, exact room, nothing ran. rows: request, then one 0 or 1 per count in the order of counts, then " + " and ".join(MEASURES), **out), indent=1)
    (model.DATA / "xlerobot_ceiling.json").write_text(re.sub(r"\[\s+((?:[\d.]+,\s+|null,\s+)*(?:[\d.]+|null))\s+\]", lambda m: "[" + " ".join(m[1].split()) + "]", text) + "\n")


if __name__ == "__main__":
    main()
