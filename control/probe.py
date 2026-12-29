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
NEAR = (.050, .065, .085, .110), (0., .5, -.5, 1., -1.)         # m farther out than the hand stands above the rim, and rad round the dish
FAR = (*NEAR[0], .140, .170, .200, .240, .280), (*NEAR[1], 1.5, -1.5, 2., -2., 2.6, -2.6, 3.1)      # asked for by Settings.far of control/feel.py
CLEAR = .014                    # m to the dish on the way there: 10 for a first build's sideways error, 4 for the arms, as FAR in control/ample.py. A hand that would come nearer first goes up
HEAD = .010                     # m between the rising hand and arm and everything else: 6 for a first build's error in height, 4 for the arms. With ROOM the belt case pressed on the cabinet with 162 N when the hands were 6 mm too high (once01 108, simulated)
RISE = .040, .025, .015         # m that it goes up. At the height of the entry it is 7 to 13 mm above the rim, and in a first build 6 mm low it pushed the bowl in 3 of 7 runs (int-study9, s9-dev01)


def find(prog, hover, beside=0., places=NEAR, over=False):
    """(place, number of collision checks). A place is dict(tag, over, above, clear_mm): joint goals of one arm beside the
    dish and ``hover`` above the believed surface, or None when no checked place exists. ``beside``: least distance to the dish, m.
    ``places``: NEAR or FAR. ``over``: where the way comes near the dish the hand first rises, and the place also has the joint goal ``up``. To one of
    FAR it always does, and one that it can't rise for is none. One of NEAR that it can't rise for is the last choice: it goes there as it always did, and the place says ``close``."""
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
    best, last, lifts = None, None, {}

    def lift(tag, i, pose, z):
        """Joints of both arms with this hand at the pose and height, or None out of reach."""
        goal, margin = kin.inverse(w.arms[tag], np.r_[pose[:2], z, pose[3:]], (base, 0., 0.), seg.cart[tag][2])
        pair = q.copy()
        pair[i] = goal
        pair[i, 3] = q[i, 3] + kin.wrap(goal[3] - q[i, 3])
        return pair if margin >= .004 else None

    def raised(tag, i):
        """(m, joints) straight above the start, or None."""
        if tag not in lifts:
            pose = kin.forward(w.arms[tag], q[i], (base, 0., 0.))
            ups = ((h, lift(tag, i, pose, pose[2] + h)) for h in RISE)
            lifts[tag] = next(((h, up) for h, up in ups if up is not None and p.edge(free, q, up, HEAD)), None)
        return lifts[tag]
    for far in places[0]:
        for turn in places[1]:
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
                close = False
                if beside and min(to_dish(tag, g) for g in goals[1:]) < beside:
                    continue
                if (over or places is FAR) and min(to_dish(tag, q + u * (goals[0] - q)) for u in np.linspace(0., 1., 13)) < CLEAR:
                    up = raised(tag, i)
                    high = up and lift(tag, i, pose, kin.forward(w.arms[tag], q[i], (base, 0., 0.))[2] + up[0])
                    if high is not None and p.edge(free, up[1], high, HEAD) and p.edge(free, high, goals[1], ROOM):
                        best = clear, dict(tag=tag, up=up[1][i].tolist(), over=high[i].tolist(), above=goals[1][i].tolist(), clear_mm=round(1e3 * clear, 1))
                        continue
                    if places is FAR or last:
                        continue
                    close = True
                if p.edge(free, q, goals[0], ROOM) and p.edge(free, goals[0], goals[1], ROOM):
                    place = clear, dict(tag=tag, over=goals[0][i].tolist(), above=goals[1][i].tolist(),
                                        clear_mm=round(1e3 * clear, 1))
                    if close:
                        last = place[0], dict(place[1], close=True)
                    else:
                        best = place
        if best:
            return best[1], p.calls
    return last and last[1], p.calls
