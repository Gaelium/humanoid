"""Two hands on a bowl, plate or bin where the usual list has no plan: more stops, more places on the rim, and an end place beside the goal.

fable.skills_bimanual tries five stops and up to twelve places on the rim, chosen where a request of the first sets needed them. In an alcove with a side counter the free ones lie between: dev150 138
plans from a stop 69 mm farther in, once03 108 from one 90 mm farther in and with the plate 6 mm beside its goal, both inside the usual gaps. Stops are cheap to refuse: most of them are out of reach.

Asked last, so no request that plans today changes. Hands that face each other come first, then the nearer end place: it moves by at most 12 mm of the 25 that count as delivered, an arm that is off uses
up the rest. Off by default (the planner switch both, score/controllers.py).
"""
from math import cos, pi, sin

import numpy as np

from fable.skills_bimanual import DOWN

from .core import search_s
from .unfold import ITEMS, Unfold

STOPS = tuple(np.round(np.arange(.12, -.30, -.03), 3).tolist())     # m farther in than the usual stop
RINGS = ((0., 0.),), *(tuple((r * cos(k * pi / 2), r * sin(k * pi / 2)) for k in (2, 1, 3, 0)) for r in (.006, .012))       # m beside the goal, towards the robot first
APART = pi, 2.88, 2.62, 2.26                    # rad between the hands on the rim, in this order: 135 degrees apart a plate turned out of one hand with the errors of a first build (dev150 138, once03 108)
BUDGET, LIMIT = 20000, 60000                    # candidates and checks of one question
EACH = .0004                                    # s per candidate that the reach alone refuses
THINKS = 60.                                    # s for all questions together


class More(Unfold):
    apart = pi

    def stops(self):
        usual = super().stops()
        return usual + [x for x in STOPS if min(abs(x - y) for y in usual) > .01]

    def spreads(self):
        if self.kind == "bin":
            return super().spreads()
        side = DOWN - self.art0[3]              # headings of the room, as there
        if self.apart == pi:
            return [x for x in super().spreads() if x[1] == pi] + [(side + b, pi) for b in np.arange(-pi / 2, pi / 2 - 1e-6, pi / 8)]
        return [(side + DOWN + b - .5 * self.apart, self.apart) for b in sorted(np.arange(-1.2, 1.21, .3), key=abs)]


def plan(case, room, prepare=None, left=np.inf, **options):
    """-> (program or None, note). As control.upward.plan. ``prepare``: here only whether rig/planner.c answers."""
    if room["item"] not in ITEMS:
        return None, dict(tried=0, why="two hands on a dish or bin only")
    from rig.planner import pair
    tried = calls = asked = 0
    how, prog, more, log = None, None, {}, {}

    def spent():
        return round(search_s(calls, how or "", room["item"], asked) + EACH * tried, 2)
    for apart, (gx, gy) in ((a, g) for ring in RINGS for a in (APART if room["item"] != "bin" else APART[:1]) for g in ring):
        if asked and spent() * (asked + 1) / asked > min(left, THINKS):
            break
        skill = More(case, room, seed=case["seed"], budget=BUDGET, checks=LIMIT, **options)
        skill.apart = apart
        how = pair(skill) if prepare else None
        skill.art1 = skill.art1 + np.array([gx, gy, 0., 0.])
        prog = skill.plan()
        tried, calls, asked, log = tried + skill.tried, calls + skill.p.calls, asked + 1, skill.summary()
        if prog is not None:
            prog.notes["place_shift_mm"] = round(1e3 * float(np.hypot(gx, gy)), 1)
            more = dict(first_mm=prog.notes["place_shift_mm"], apart_deg=round(float(np.degrees(apart))))
            break
    return prog, dict(tried=tried, checks=calls, asked=asked, found=prog is not None, think_s=spent(), stages=log.get("stages"), witness=log.get("witnesses"), **more)
