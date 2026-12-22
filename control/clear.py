"""Move a canister that blocks the goal, then do the requested task on the same plant (step 5).

This is another scene than the original benchmark, where the canisters are fixed: here the blocking one is a free
body. Its requests stand in clear_requests.json and its results never count toward the original score.

Both actions are planned by the existing one-arm skill in the believed room. The first program is played in phases
"+Clear ...", during which the scorer's program clock waits; the task itself is scored by the unchanged gates, from
the place where the article stood at the start of the run. The canister is judged too: it must stand upright within
25 mm of its new place and must not be moved again.
"""
import contextlib
import json
from math import acos, degrees
from pathlib import Path
import time
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from fable import g7, hardware
from fable.plan import Context
from fable.recover import anchored
from fable.skills import FLOOR, goal_pose
from rig import api
from robot import home_domain as domain, home_room

from . import sim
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


def free_canister(x, y, z):
    def edit(doc):
        doc.find("worldbody").append(ET.fromstring(
            f'<body name="canister" pos="{x:.7g} {y:.7g} {z + .0001:.7g}"><freejoint name="canister"/>'
            f'<geom name="can" type="cylinder" pos="0 0 {HEIGHT / 2}" size="{RADIUS} {HEIGHT / 2}" mass="{MASS}" '
            f'priority="1" friction="{MU} .003 .0001" condim="4" rgba="{home_room.BERRY}"/></body>'))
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


def first_action(case, room, j, at, spot):
    """Program that takes the canister to ``spot`` and brings the arm and the base back to the start."""
    ox, oy = room["x"] + room["drive"], room["y"]
    d = dict(without(room, j), item="cup", dims=[2 * RADIUS, 2 * RADIUS, HEIGHT, MASS], x=at[0] - room["drive"], y=at[1],
             yaw=0., mu=MU, base_fraction=1., shape="standard")
    d.pop("facets", None)
    d["neighbors"] = [[ox + u - at[0], oy + v - at[1], l] for u, v, l in d["neighbors"]]
    with scene("clear-first", fixed_article(room)) as name, anchored((np.array([*spot, room["z"]]), 0.)):
        skill = g7.skill_for(dict(case, task="cup", mode="M", variant=name), d, dict(BUDGET))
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


def plan(case, room):
    """(first program, task program, info). Both programs are None when nothing was found; info says why."""
    t = time.perf_counter()
    ox, oy = room["x"] + room["drive"], room["y"]
    goal = goal_pose(room)[0]
    gaps = [float(np.hypot(ox + u - goal[0], oy + v - goal[1])) for u, v, _ in room["neighbors"]]
    info = dict(refused="no canister", tried=0)
    if not gaps:
        return None, None, info
    j = int(np.argmin(gaps))
    at, places = spots(room, j, goal)
    info.update(canister=j, from_goal_mm=round(1e3 * gaps[j], 1), start=at.tolist(), refused="task")
    alone = g7.skill_for(dict(case, mode="M"), without(room, j), {}).plan()
    if alone is not None:                           # otherwise the canister is not what blocks the task
        info["refused"] = "canister"
        for spot in places:
            info["tried"] += 1
            first, _ = first_action(case, room, j, at, spot)
            if first is None:
                continue
            info["refused"] = "both"
            after = dict(room, neighbors=[list(n) for n in room["neighbors"]])
            after["neighbors"][j] = [spot[0] - ox, spot[1] - oy, 0.]
            second = g7.skill_for(dict(case, mode="M"), after, {}).plan()
            if second is not None:
                info.update(refused=None, spot=spot.tolist(), plan_s=round(time.perf_counter() - t, 1))
                return first, second, info
    info["plan_s"] = round(time.perf_counter() - t, 1)
    return None, None, info


class Clear(Part):
    """Plays the first program before the task program starts."""

    def __init__(self, ctl, first):
        super().__init__(ctl)
        self.first = first

    def before(self, name):
        first, self.first = self.first, None
        if first is None:
            return
        for k in range(round(first.duration / self.ctl.step_s)):
            phase, goals, x, speed, closed = first.at(round(k * self.ctl.step_s, 7))
            yield self.ctl.send(api.Command(
                t=0., q={"a": np.array(goals[0]), "b": np.array(goals[1])}, base=(x, speed), phase="+Clear " + phase,
                jaw={t: api.Grip(first.gap, first.effort if t in closed else None) for t in "ab"}))


class Robot(sim.Robot):
    """The plant with the blocking canister as a free body."""

    def __init__(self, c, plan, info, world=None, hand=None, **kw):
        world = world or c["room"]
        moved = np.array([world["x"] + world["drive"], world["y"]]) - info["believed"]
        x, y = np.array(info["start"]) + moved
        with scene("clear-plant", *hardware.VARIANTS.get(hand, ()), free_canister(x, y, world["z"])) as name:
            super().__init__(dict(c, variant=name), plan, world=without(world, info["canister"]), **kw)
        self.can = self.v.body("canister")
        self.can_pads = {(i, self.m.geom("can").id) for i in self.mon.pad}
        self.spot = np.array([*(np.array(info["spot"]) + moved), world["z"]])
        self.can_tilt = self.can_moved = 0.
        self.left = None

    def step(self, command):
        clearing = command.phase.startswith("+Clear")
        self.task.allowed = self.task.allowed | self.can_pads if clearing else self.task.allowed - self.can_pads
        if not clearing and self.left is None:
            self.left = self.can.xpos.copy()
        reading = super().step(command)
        self.can_tilt = max(self.can_tilt, self.tilt())
        if self.left is not None:
            self.can_moved = max(self.can_moved, float(np.linalg.norm(self.can.xpos - self.left)))
        return reading

    def tilt(self):
        return degrees(acos(np.clip(self.can.xmat[8], -1., 1.)))

    def score(self):
        row = super().score()
        out = dict(end_mm=1e3 * float(np.linalg.norm(self.can.xpos - self.spot)), tilt_deg=self.tilt(),
                   peak_tilt_deg=self.can_tilt, moved_after_mm=1e3 * self.can_moved)
        row["metrics"]["canister"] = out
        if out["end_mm"] > 25. or out["tilt_deg"] > 12. or out["moved_after_mm"] > 8.:
            row["events"] = [*row["events"], "canister"]
            row["event_s"] = dict(row["event_s"], canister=round(self.i * self.dt, 3))
        return row


def requests():
    return json.loads(Path(__file__).with_name("clear_requests.json").read_text())["requests"]


def one(p):
    """simq entry: one request of the list, planned and, unless ``plan_only``, executed once per entry of runs."""
    from . import run
    case = run.request(p)
    room = domain.conditions(dict(case, mode="M"))
    first, second, info = plan(case, room)
    head = dict(request={k: p[k] for k in ("task", "cell", "block", "index")}, clear=run.record.clean(info), runs=[])
    if second is None:
        return dict(head, refused=True)
    head.update(refused=False, notes=run.record.clean([first.notes, second.notes]),
                seconds=[first.duration, second.duration])
    if not p.get("plan_only"):
        info["believed"] = np.array([room["x"] + room["drive"], room["y"]])
        head["runs"] = [run.execute(case, second, clear=(first, info), **r) for r in p.get("runs", [{}])]
    return head
