"""Scene variant in which the canister that blocks the goal is a free body (package 3, step 5).

In the original scenes the canisters are fixed. Results of this variant therefore never count toward the original
score: the set is called "canister45" in every record. Its requests stand in clear_requests.json. The article is judged by
the unchanged gates, from the place where it stood at the start of the run. The canister is judged too: it must
stand upright within 25 mm of its new place and must not be moved again, or the run has event "canister" and, so that the
scorer counts a wrong end state, "place".

    python -m simq submit --batch NAME --track pkg3 --entry plant.clear:one --jobs jobs.jsonl
    a job is one row of requests() with {"conditions": ["none"], "options": {}}
"""
import json
from math import acos, degrees
from pathlib import Path
from unittest.mock import patch
from xml.etree import ElementTree as ET

import numpy as np

from control import clear
from control.clear import HEIGHT, MASS, MU, RADIUS
from fable import hardware
from robot import home_room

from . import attempts


def free_canister(x, y, z):
    def edit(doc):
        doc.find("worldbody").append(ET.fromstring(
            f'<body name="canister" pos="{x:.7g} {y:.7g} {z + .0001:.7g}"><freejoint name="canister"/>'
            f'<geom name="can" type="cylinder" pos="0 0 {HEIGHT / 2}" size="{RADIUS} {HEIGHT / 2}" mass="{MASS}" '
            f'priority="1" friction="{MU} .003 .0001" condim="4" rgba="{home_room.BERRY}"/></body>'))
    return edit


class Robot(attempts.Robot):
    """The plant with the blocking canister as a free body."""

    def __init__(self, c, plan, options=None, world=None, **kw):
        world, info = world or c["room"], plan.canister
        moved = np.array([world["x"] + world["drive"], world["y"]]) - info["believed"]
        x, y = np.array(info["start"]) + moved
        edits = hardware.VARIANTS.get(c.get("variant"), ())
        with clear.scene("clear-plant", *edits, free_canister(x, y, world["z"])) as name:
            super().__init__(dict(c, variant=name), plan, options, world=clear.without(world, info["canister"]), **kw)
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
            row["events"] = [*row["events"], "canister", *(["place"] if "place" not in row["events"] else [])]
            row["event_s"] = dict(row["event_s"], canister=round(self.i * self.dt, 3))
        self.row = out
        return row


def requests():
    return json.loads(Path(__file__).with_name("clear_requests.json").read_text())["requests"]


def one(p):
    """simq entry, scored by score.run like every other request, but planned by control.clear."""
    import plant
    from score import controllers, run
    found, robots, build = {}, [], plant.robot

    def known(case, room, **_):
        prog, found["info"] = clear.plan(case, room)
        return controllers.Plan(prog, None if prog else "no_path", room, dict(clear=found["info"]))

    def make(*a, **k):
        robots.append(build(*a, **k))
        return robots[-1]
    options = dict(p.get("options", {}), clear=True)
    with patch.object(controllers, "known", known), patch.object(plant, "robot", make):
        out = run.one(dict(p, set=p["block"], controller="known", options=options))
    for r, bot in zip([r for r in out["runs"] if r["executed"]], robots):
        r["metrics"]["canister"] = bot.row
    for r in out["runs"]:
        r["request"]["set"] = "canister45"
    return out
