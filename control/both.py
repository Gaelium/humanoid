"""Two hands on a bowl, plate or bin where the usual list has no plan: more stops, more places on the rim, and an end place beside the goal.

fable.skills_bimanual tries five stops and up to twelve places on the rim, chosen where a request of the first sets needed them. In an alcove with a side counter the free ones lie between: dev150 138
plans from a stop 69 mm farther in, once03 108 from one 90 mm farther in and with the plate 18 mm beside its goal, both inside the usual gaps. Stops are cheap to refuse: most of them are out of reach.

Asked last, so no request that plans today changes. The end place moves by at most 18 mm of the 25 that count as delivered (as in control/wide.py), the nearest first: an arm that is off uses up the
rest. Off by default (the planner switch both, score/controllers.py).
"""
from math import cos, pi, sin

import numpy as np

from fable.skills_bimanual import DOWN

from .core import search_s
from .unfold import ITEMS, Unfold

STOPS = tuple(np.round(np.arange(.12, -.30, -.03), 3).tolist())     # m farther in than the usual stop
RINGS = (0., 0.), *((r * cos(k * pi / 4), r * sin(k * pi / 4)) for r in (.006, .012, .018) for k in (4, 3, 5, 2, 6, 1, 7, 0))       # m beside the goal, towards the robot first
BUDGET, LIMIT = 20000, 300000                   # candidates and checks of one end place
EACH = .0004                                    # s per candidate that the reach alone refuses
THINKS = 45.                                    # s for all end places together


class More(Unfold):
    def stops(self):
        usual = super().stops()
        return usual + [x for x in STOPS if min(abs(x - y) for y in usual) > .01]

    def spreads(self):
        usual = super().spreads()
        if self.kind == "bin":
            return usual
        side = DOWN - self.art0[3]              # headings of the room, as there
        near = [(side + DOWN + b - half, 2. * half) for half in (1.31, 1.13) for b in np.arange(-1.2, 1.21, .3)]
        return usual + [(side + b, pi) for b in np.arange(-pi / 2, pi / 2 - 1e-6, pi / 8)] + near


def plan(case, room, prepare=None, left=np.inf, **options):
    """-> (program or None, note). As control.upward.plan. ``prepare``: here only whether rig/planner.c answers."""
    if room["item"] not in ITEMS:
        return None, dict(tried=0, why="two hands on a dish or bin only")
    from rig.planner import pair
    tried = calls = asked = 0
    how, prog, more, log = None, None, {}, {}

    def spent():
        return round(search_s(calls, how or "", room["item"], asked) + EACH * tried, 2)
    for gx, gy in RINGS:
        if asked and spent() * (asked + 1) / asked > min(left, THINKS):
            break
        skill = More(case, room, seed=case["seed"], budget=BUDGET, checks=LIMIT, **options)
        how = pair(skill) if prepare else None
        skill.art1 = skill.art1 + np.array([gx, gy, 0., 0.])
        prog = skill.plan()
        tried, calls, asked, log = tried + skill.tried, calls + skill.p.calls, asked + 1, skill.summary()
        if prog is not None:
            prog.notes["place_shift_mm"] = round(1e3 * float(np.hypot(gx, gy)), 1)
            more = dict(first_mm=prog.notes["place_shift_mm"])
            break
    return prog, dict(tried=tried, checks=calls, places=asked, found=prog is not None, think_s=spent(), stages=log.get("stages"), witness=log.get("witnesses"), **more)
