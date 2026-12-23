"""Move a canister that blocks the goal, then do the requested task on the same plant (step 5).

Both actions are planned by the existing one-arm skill in the believed room. The first program is played in phases
"+Clear ...", during which the scorer's program clock waits. The scene with a movable canister, its request list and
its rules are plant/clear.py.
"""
import contextlib
import time
from xml.etree import ElementTree as ET

import numpy as np

from fable import hardware, skills
from fable.plan import Context
from fable.skills import FLOOR, goal_pose
from rig import api
from robot import home_room

from .core import Part

RADIUS, HEIGHT, MASS, MU = .029, .124, .35, .5      # the drawn canister, taken as a filled can (assumed)
BUDGET = dict(checks=12000)    # for the canister; the task keeps the default search, a smaller one refused two of three cups
SPOTS = 6                       # places tried before giving up


@contextlib.contextmanager
def scene(name, *edits):
    hardware.VARIANTS[name] = edits
    try:
        yield name
    finally:
        del hardware.VARIANTS[name]


@contextlib.contextmanager
def anchored(point):
    """Plan to a place in the world, heading 0. As fable.recover.anchored, which pulls in the whole batch runner."""
    original = skills.goal_pose
    skills.goal_pose = lambda d: (np.array(point, dtype=float), -d["yaw"])
    try:
        yield
    finally:
        skills.goal_pose = original


def fixed_article(room):
    """The requested article as an obstacle that does not move, for planning the first action."""
    def edit(doc):
        body = ET.fromstring(home_room.article(room))
        body.remove(body.find("freejoint"))
        for node in body.iter():
            if "name" in node.attrib:
                node.set("name", "kept_" + node.get("name"))
        doc.find("worldbody").append(body)
    return edit


def without(room, j):
    d = dict(room, neighbors=[n for i, n in enumerate(room["neighbors"]) if i != j])
    d["clutter"] = len(d["neighbors"])
    return d


def spots(room, j, goal):
    """Free places on the worktop for canister j, nearest first, in the world frame."""
    ox, oy = room["x"] + room["drive"], room["y"]
    at = np.array([ox + room["neighbors"][j][0], oy + room["neighbors"][j][1]])
    keep = [(np.array([ox, oy]), .17), (goal[:2], .19)]
    keep += [(np.array([ox + u, oy + v]), .10) for i, (u, v, _) in enumerate(room["neighbors"]) if i != j]
    near, wall = room["drive"] + room["front"], room["drive"] + room["wall"]
    half = min(.66, .5 * room["aisle"] - .03)
    grid = [np.array([x, y]) for x in np.arange(near + .06, wall - .05, .04)
            for y in np.arange(-half + .06, half - .05, .04)]
    grid = [p for p in grid if all(np.linalg.norm(p - c) >= r for c, r in keep)]
    grid.sort(key=lambda p: np.linalg.norm(p - at))
    out = []
    for p in grid:
        if all(np.linalg.norm(p - q) >= .09 for q in out):
            out.append(p)
    return at, out[:SPOTS]


def made(case, room, prepare, **budget):
    skill = skills.make(case, room, **budget)
    if prepare:
        prepare(skill)
    return skill


def first_action(case, room, j, at, spot, prepare=None):
    """Program that takes the canister to ``spot`` and brings the arm and the base back to the start."""
    ox, oy = room["x"] + room["drive"], room["y"]
    d = dict(without(room, j), item="cup", dims=[2 * RADIUS, 2 * RADIUS, HEIGHT, MASS], x=at[0] - room["drive"], y=at[1],
             yaw=0., mu=MU, base_fraction=1., shape="standard")
    d.pop("facets", None)
    d["neighbors"] = [[ox + u - at[0], oy + v - at[1], l] for u, v, l in d["neighbors"]]
    edits = hardware.VARIANTS.get(case.get("variant"), ())
    with scene("clear-first", *edits, fixed_article(room)) as name, anchored([*spot, room["z"]]):
        skill = made(dict(case, task="cup", variant=name), d, prepare, **BUDGET)
        prog = skill.plan()
        if prog is None:
            return None, skill
        w, tag = skill.w, prog.primary
        q0 = prog.q.copy()
        stow = np.stack([w.stow["a"], w.stow["b"]])
        w.rest = {t: w.stow[t] for t in "ab"}
        pose = w.obj_home.copy()
        pose[:2] = spot
        free = Context(base=prog.base, gaps=tuple(prog.gap if t == tag else .092 for t in "ab"), article=tuple(pose))
        path = skill.p.connect(free, q0, stow, tags=tag, budget=1500, need=FLOOR)
        if path is None:
            return None, skill
    for q in path[1:]:
        prog.add("Reach", 1.2, joints={tag: q["ab".index(tag)]})
    prog.add("Back", 1.5, base=0.)
    prog.add("Settle", .3)
    return prog.finish(), skill


def plan(case, room, prepare=None):
    """(task program, info). The program carries the first one as ``prog.clear`` and the place of the canister as
    ``prog.canister``. It is None when nothing was found; info says why. ``prepare`` is called with every new skill before it
    plans, for example rig.planner.accelerate, which a controller may not import."""
    t = time.perf_counter()
    ox, oy = room["x"] + room["drive"], room["y"]
    goal = goal_pose(room)[0]
    gaps = [float(np.hypot(ox + u - goal[0], oy + v - goal[1])) for u, v, _ in room["neighbors"]]
    info = dict(refused="no canister", tried=0)
    if not gaps:
        return None, info
    j = int(np.argmin(gaps))
    at, places = spots(room, j, goal)
    info.update(canister=j, from_goal_mm=round(1e3 * gaps[j], 1), start=at.tolist(), refused="task")
    alone = made(case, without(room, j), prepare).plan()
    if alone is not None:                           # otherwise the canister is not what blocks the task
        info["refused"] = "canister"
        for spot in places:
            info["tried"] += 1
            first, _ = first_action(case, room, j, at, spot, prepare)
            if first is None:
                continue
            info["refused"] = "both"
            after = dict(room, neighbors=[list(n) for n in room["neighbors"]])
            after["neighbors"][j] = [spot[0] - ox, spot[1] - oy, 0.]
            second = made(case, after, prepare).plan()
            if second is not None:
                info.update(refused=None, spot=spot.tolist(), plan_s=round(time.perf_counter() - t, 1))
                second.clear, second.canister = first, dict(info, believed=[ox, oy])
                return second, info
    info["plan_s"] = round(time.perf_counter() - t, 1)
    return None, info


class Clear(Part):
    """Plays the first program before the task program starts."""

    def __init__(self, ctl):
        super().__init__(ctl)
        self.first = getattr(ctl.prog, "clear", None)
        ctl.log["clear"] = dict(on=self.first is not None, **({} if self.first else dict(why="no canister in the plan")))

    def before(self, name):
        first, self.first = self.first, None
        if first is None:
            return
        for k in range(round(first.duration / self.ctl.step_s)):
            phase, goals, x, speed, closed = first.at(round(k * self.ctl.step_s, 7))
            yield self.ctl.send(api.Command(
                t=0., q={"a": np.array(goals[0]), "b": np.array(goals[1])}, base=(x, speed), phase="+Clear " + phase,
                jaw={t: api.Grip(first.gap, first.effort if t in closed else None) for t in "ab"}))
