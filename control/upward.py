"""Reach in under a low board or cabinet with the fingers tilted up, where one arm finds no plan with a level or falling hand.

On this body the belt case lies 154 mm above the wrist, and the pads of a level hand reach 52 mm below it, so a level hand needs 206 mm between a support and what hangs over it
once the wrist is in there too. The gears of the wrist reach only 23 mm down. A hand whose fingers rise by 10 to 25 degrees keeps its pads off the support while the wrist
sits as low as those gears allow: 177 mm, and the gaps. No list of grasps has such a hand, and control/wide.py draws headings downwards only.

Asked last, so no request that plans today changes. The gaps are the usual ones. The hand comes in level from the open and leaves the same way, the article is lifted a few millimetres
by raising the wrist or by tilting the hand a little more about it, shown in the open, and set down like any other. Off by default (the planner switch upward, score/controllers.py).
"""
from math import cos, hypot, sin

import numpy as np

from fable import kin, skills

from . import wide
from .core import COMPILED, CHECK, SETUP, search_s

DRAWS, REFINED, TRIED, CHECKS = 10000, 15000, 300, 200000       # as in control/wide.py, fewer: there is less to choose from
UP = -.75, -.06                                 # rad, pitch of the hand: fingers up
HOLD = .150, .176                               # m from the wrist to the axis of the article: the steel of the pads ends at 170, the strip in front of it at 182
RISES = ((.012, 0.), (.010, 0.), (.008, 0.), (.0065, 0.), (.004, .03), (.002, .045), (0., .055), (0., .065))    # m that the wrist rises, rad that the hand tilts more
BACKS = (.46, .42, .38, .34, .30, .26, .22, .18, .14, .10)      # m, ways in and out, level
FAST = .25                                      # m/s, highest speed of the hand on them
WRIST = .155                                    # m from the wrist to the TCP


class Search(wide.Search):
    def draw(self):
        z = super().draw()
        return dict(z, pitch=float(self.rng.uniform(*UP)), xc=float(self.rng.uniform(*HOLD)))

    def near(self, z, s):
        out = super().near(z, s)
        return dict(out, pitch=float(np.clip(z["pitch"] + s * self.rng.normal(0, .1), *UP)), xc=float(np.clip(z["xc"] + s * self.rng.normal(0, .008), *HOLD)))


def raised(pose, dz, tilt):
    """The hand with its wrist dz higher and tilted up by ``tilt`` about it."""
    out = np.array(pose, dtype=float)
    a, b = pose[4], pose[4] - tilt
    out[:3] += WRIST * np.array([cos(pose[3]) * (cos(b) - cos(a)), sin(pose[3]) * (cos(b) - cos(a)), sin(a) - sin(b)]) + (0., 0., dz)
    out[4] = b
    return out


def ways(skill):
    """Level ways in and out, and carries that leave the opening low. They take the place of the skill's own, which rise or follow the hand's axis."""
    def offsets(arm, pose, where, branch, least=0.):
        backs = [b for b in (BACKS[::-1] if least else BACKS) if b >= least]
        out = []
        for b in backs:
            for m in ((-b * cos(pose[3]), -b * sin(pose[3]), 0.), (-b, 0., 0.)):
                cand = skills.shifted(pose, m)
                if kin.inverse(arm, cand, where, branch)[1] >= 0.:
                    out.append(cand)
        return out

    def carries(grip, put, lip, rise):
        for dz, tilt in RISES:
            for back in (.24, .32, .40, .48, .18):
                a, e = raised(grip, dz, tilt), raised(put, dz, tilt)
                b, d = skills.shifted(a, (-back, 0., 0.)), np.array(e)
                d[0] = min(b[0], e[0])
                c = .5 * (b + d)
                c[3], c[2] = b[3], max(grip[2], put[2]) + skills.APEX
                yield float(a[2] - grip[2]), [a, b, c, d, e]
    skill.offsets, skill.carries = offsets, carries


def slower(prog, fast=FAST):
    """Longer segments where the hand would pass the opening faster than ``fast``."""
    late = 0.
    for s in prog.segments:
        length = max((float(np.linalg.norm(b[:3] - a[:3])) for a, b, _ in s.cart.values()), default=0.)
        more = max(0., 1.875 * length / fast - (s.t1 - s.t0)) if s.name in ("Enter", "Transfer", "Withdraw") else 0.
        s.t0, s.t1 = round(s.t0 + late, 5), round(s.t1 + late + more, 2)
        late = round(late + more, 5)
    for a, b in zip(prog.segments, prog.segments[1:]):
        b.t0 = a.t1
    prog.path.t[:] = [prog.path.t[0], *(s.t1 for s in prog.segments)]
    return prog.finish()


def plan(case, room, prepare=None, left=np.inf, **options):
    """-> (program or None, note). As control.wide.plan."""
    if room["item"] not in skills.SINGLE or room["item"] == "spoon":
        return None, dict(tried=0, why="one arm and an article that stands only")
    skill = skills.make(case, room, **options)
    how = prepare(skill) if prepare else None
    kept = wide.DRAWS, wide.REFINED
    s, prog = Search(skill, case["seed"]), None
    try:
        wide.DRAWS, wide.REFINED = DRAWS, REFINED
        pool = s.best()
    finally:
        wide.DRAWS, wide.REFINED = kept
    ways(skill)
    tried, more, poses = 0, {}, s.checks
    each = COMPILED if how == "c" else CHECK

    def whole(z):
        nonlocal tried
        tcp, width = s.grasp(z)
        g = skills.Grasp(f"up{tried}", tcp, width, 5. if room["item"] == "block" else 9., f"up{tried}")
        tried += 1
        c, parts = skill.candidate(z["tag"], z["branch"], z["shift"], g, s.origin, s.goal + [z["gx"], z["gy"], 0.], s.theta + z["turn"])
        found = None if c is None else slower(skill.program((c, dict(parts, turn=z["turn"]))))
        return found if found is not None and found.check["feasible"] else None
    for v, z in pool[:TRIED]:
        if v < skill.near or skill.p.calls > CHECKS or SETUP + each * (s.checks + skill.p.calls) > left:
            break
        prog = whole(z)
        if prog is not None:
            break
    if prog is not None:
        first = hypot(z["gx"], z["gy"])
        nearer = wide.closer(s, whole, z, pool, lambda: SETUP + each * (s.checks + skill.p.calls) > left, prog.screen - wide.LESS)
        prog, more = nearer or prog, dict(first_mm=round(1e3 * first, 1), nearer=nearer is not None)
        prog.notes["up_deg"] = round(float(-np.degrees(kin.forward(prog.arms[prog.primary], next(x for x in prog.segments if x.name == "Grip").q0["ab".index(prog.primary)])[4])), 1)
    checks = s.checks + skill.p.calls
    return prog, dict(tried=tried, checks=checks, poses=poses, best_mm=round(1e3 * pool[0][0], 1), found=prog is not None, think_s=search_s(checks, how, room["item"]),
                      stages=dict(skill.log), witness={k: dict(v.most_common(2)) for k, v in skill.witness.items() if v}, **more)