"""Scene variant in which the canister that blocks the goal is a free body (package 3, step 5).

In the original scenes the canisters are fixed. Results of this variant therefore never count toward the original score. Its
requests stand in clear_requests.json: 45 public ones that the known-room planner refused because of a canister. The article is
judged by score.run like any other, from the place where it stood at the start of the run. The canister is judged too: it must
stand upright within 25 mm of its new place and must not be moved again, or the run has event "canister" and, so that the
scorer counts a wrong end state, "place".

    python -m plant.clear jobs > jobs.jsonl
    python -m simq submit --batch NAME --track pkg3 --entry plant.clear:one --jobs jobs.jsonl
    python -m plant.clear table NAME

The table is their own. A result line has its records under "canister45" and not under "runs", so score.table cannot mix them
with others, and ``table`` takes nothing else.
"""
import argparse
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

SET = "canister45"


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
        row["metrics"]["canister"] = dict(out, ok=True)
        if out["end_mm"] > 25. or out["tilt_deg"] > 12. or out["moved_after_mm"] > 8.:
            row["events"] = [*row["events"], "canister", *(["place"] if "place" not in row["events"] else [])]
            row["event_s"] = dict(row["event_s"], canister=round(self.i * self.dt, 3))
            row["metrics"]["canister"]["ok"] = False
        return row


def requests():
    return json.loads(Path(__file__).with_name("clear_requests.json").read_text())["requests"]


def request(index, public=None):
    """As score.sets.request, which it asks for the ``public`` one, under the name and number in this list."""
    from score import sets
    row = requests()[index]
    return dict((public or sets.request)(row["block"], row["index"]), set=SET, index=index)


def one(p):
    """simq entry: score.run:one on this list, planned by control.clear. {"index": 0, "conditions": ["none"], "options": {}}"""
    from rig.planner import accelerate
    from score import controllers, run, sets

    def known(case, room, fast=True):
        how = []
        prog, info = clear.plan(case, room, (lambda skill: how.append(accelerate(skill))) if fast else None)
        return controllers.Plan(prog, None if prog else "no_path", room, dict(clear=info, fast=", ".join(dict.fromkeys(how)) or "python: switched off"))
    with patch.object(controllers, "known", known), patch.object(run, "KEEP", [*run.KEEP, "canister"]), \
            patch.object(sets, "request", lambda name, index, claim=None, public=sets.request: request(index, public)), \
            patch.object(sets, "salt", lambda name, claim=None, salt=sets.salt: salt(sets.DEV)):
        out = run.one(dict(p, set=SET, controller="known", options=dict(p.get("options", {}), clear=True)))
    return {SET: out["runs"], "replay": out["replay"]}


def load(names):
    """-> (runs, jobs without a result), as score.table.load."""
    from score import sets, table
    lines = table.lines

    def mine(name):
        out = []
        for x in lines(name):
            if x["status"] == "done" and SET not in x["record"] or x["params"].get("set") != SET:
                raise ValueError(f"{name} is not a batch of plant.clear")
            out.append(dict(x, record=dict(runs=x["record"][SET])) if x["status"] == "done" else x)
        return out

    def identity(name, index):
        r = request(index)
        return {k: r[k] for k in ("set", "index", "task", "cell", "familiar", "seed")}
    with patch.object(table, "lines", mine), patch.object(sets, "identity", identity):
        return table.load(names)


def text(runs, bad, unfinished=0):
    """The table of score.table, and below it what became of the canisters."""
    from score import table
    stood = [r["metrics"]["canister"] for r in runs if "canister" in r["metrics"]]
    why = [r["metrics"].get("clear", {}).get("refused") for r in runs if r["refusal"]]
    return "\n".join([
        f"{SET}: the canister can be moved here. ANOTHER SCENE than in every other set: do not add or compare these numbers",
        table.text(table.summary(runs), runs, bad, unfinished), "",
        f"canister left standing in its new place, and not touched again: {sum(z['ok'] for z in stood)} of {len(stood)} executed runs, "
        f"farthest {max((z['end_mm'] for z in stood), default=0.):.1f} mm from it",
        f"refused in {len(why)} runs: " + (", ".join(f"{w} {why.count(w)}" for w in dict.fromkeys(why)) or "-")
        + ' ("canister": no free place that the hand reaches; "both": then the task has no path; "task": it has none without the canister either)'])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("do", choices=("jobs", "table"))
    ap.add_argument("batches", nargs="*")
    ap.add_argument("--conditions", default="none,tuned,mid,firstbuild")
    ap.add_argument("--more", default="{}", help="further parameters of every job, as JSON")
    a = ap.parse_args()
    if a.do == "jobs":
        for i in range(len(requests())):
            print(json.dumps(dict(json.loads(a.more), set=SET, index=i, controller="known", conditions=a.conditions.split(","))))
        return
    from score import table
    try:
        print(text(*load(a.batches), table.unfinished(a.batches)))
    except ValueError as error:
        raise SystemExit(str(error))


if __name__ == "__main__":
    main()
