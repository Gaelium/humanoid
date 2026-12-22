"""Can the hand still get into the rooms? Plan-only screen of the Fable planner with a hand variant.

  python -m simq submit --batch NAME --track pkg5 --entry hardware.hand.reach:plan --jobs jobs.jsonl
  a job: {"variant": "hand_pair", "task": "shelf", "first": 0, "count": 5}

Requests are the 50 changed-room G7 development requests of a task (cells room and both), in file order, as in the
recorded screen fable/evidence/fxhw02.json: shelf 0 of 50 on the reference robot, 42 of 50 with flatmixed. A planned request is a path the planner
found free of contact in the exact room model. It is not a delivery, so these rows are plan/1, not run/1.
"execute": true also runs the plan with exact readings (mode M). Meant for one smoke, to see that the hand works there.
"""
import time

import numpy as np

from fable import g7

from . import mjcf


def rows(task, cells=("room", "both")):
    return [c for c in g7.requests({task}) if c["cell"] in cells]


def plan(p):
    cases, out = rows(p["task"], p.get("cells", ("room", "both"))), []
    with mjcf.installed():
        for case in cases[p["first"]:p["first"] + p["count"]]:
            start = time.perf_counter()
            r = g7.attempt((case, ["M"], dict(variant=p["variant"], plan_only=not p.get("execute")), "pkg5"))[0]
            search = r.get("search") or {}
            out.append(dict(seed=case["seed"], cell=case["cell"], planned=bool(r.get("planned") or r["executed"]), passed=r["passed"],
                            events=r["events"], error=r.get("error"), metrics=r.get("metrics"),
                            plan_s=round(time.perf_counter() - start, 1), search={k: v for k, v in search.items() if k in ("stage", "witness", "tried")}))
    return dict(format="plan/1", source="sim", controller="fable planner", variant=p["variant"], task=p["task"], of=len(cases),
                planned=int(np.sum([r["planned"] for r in out])), n=len(out), runs=out)
