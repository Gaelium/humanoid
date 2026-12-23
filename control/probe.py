"""Where one hand can touch the bare surface beside a dish that two hands are about to hold.

Planned in the believed room with the clearance checks of ``fable.plan``; nothing here reads the true room. The
hand leaves the pose before the entry, points straight down beside the dish and sinks. The rim itself is no height
reference: a finger on it would push the dish.
"""
from math import atan2, cos, pi, sin

import numpy as np

from fable import kin
from fable.plan import Context, Planner
from fable.skills_bimanual import SUPPORTS, ExactWorld

from .feel import lowest

ROOM = .004                     # m, clearance of the probing hand to everything but the surface
INSIDE = .050                   # m, from the TCP to the edge of the surface


def find(prog, hover, beside=0.):
    """(place, number of collision checks). A place is dict(tag, over, above, clear_mm): joint goals of one arm beside the
    dish and ``hover`` above the believed surface, or None when no checked place exists. ``beside``: least distance to the dish, m."""
    c = prog.c
    d = c["room"]
    w = ExactWorld(c, max(.012, beside + .002))

    def to_dish(tag, q):
        p.apply(free, q)
        return min((w.exact(g, o) if gap is None else gap for (g, o), gap in w.pairs().items()
                    if w.article[g] != w.article[o] and w.names[g if w.article[o] else o][:1] == tag), default=w.margin)
    p = Planner(w)
    seg = next(s for s in prog.segments if s.name == "Enter")
    _, q, base, _, _ = prog.at(seg.t0)
    top = w.m.geom("surface").id
    centre, half = w.m.geom_pos[top][:2], w.m.geom_size[top][:2]
    free = Context(base=base, gaps=(prog.gap,) * 2)
    best = None
    for far in (.050, .065, .085, .110):
        for turn in (0., .5, -.5, 1., -1.):
            for i, tag in enumerate("ab"):
                pose = kin.forward(w.arms[tag], q[i], (base, 0., 0.))
                a = atan2(pose[1] - d["y"], pose[0] - d["x"] - d["drive"]) + turn
                pose[:2] += far * cos(a), far * sin(a)
                pose[4] = .5 * pi
                if (np.abs(pose[:2] - centre) > half - INSIDE).any():
                    continue
                touch = d["z"] + lowest(kin.hand_axes(pose))
                goals = []
                for z in (max(pose[2], touch + hover), touch + hover, touch + .0005):
                    pose[2] = z
                    goal, margin = kin.inverse(w.arms[tag], pose, (base, 0., 0.), seg.cart[tag][2])
                    goal[3] = q[i, 3] + kin.wrap(goal[3] - q[i, 3])
                    pair = q.copy()
                    pair[i] = goal
                    if margin < .004:
                        break
                    goals.append(pair)
                if len(goals) < 3 or np.abs(goals[0][i] - q[i])[1:].max() > 1.6:
                    continue
                room, _, fixed = p.clearance(free.moved(held=tag, graze=SUPPORTS), goals[2])
                clear = min(room, *(p.clearance(free, g)[0] for g in goals[:2]))
                if not fixed or clear < ROOM or (best and clear <= best[0] + 1e-4):
                    continue
                if beside and min(to_dish(tag, g) for g in goals[1:]) < beside:
                    continue
                if p.edge(free, q, goals[0], ROOM) and p.edge(free, goals[0], goals[1], ROOM):
                    best = clear, dict(tag=tag, over=goals[0][i].tolist(), above=goals[1][i].tolist(),
                                       clear_mm=round(1e3 * clear, 1))
        if best:
            return best[1], p.calls
    return None, p.calls
