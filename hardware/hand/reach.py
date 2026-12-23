"""Can the hand still get into the rooms? Plan-only screen of the Fable planner with a hand variant.

  python -m simq submit --batch NAME --track pkg5 --entry hardware.hand.reach:plan --jobs jobs.jsonl
  a job: {"variant": "hand_pair", "task": "shelf", "first": 0, "count": 5}

Requests are the 50 changed-room G7 development requests of a task (cells room and both), in file order, as in the
recorded screen fable/evidence/fxhw02.json: shelf 0 of 50 on the reference robot, 42 of 50 with flatmixed. A planned request is a path the planner
found free of contact in the exact room model. It is not a delivery, so these rows are plan/1, not run/1.
  python -m hardware.hand.reach table NAME        both hands on the requests both have

"execute": true also runs the plan with exact readings (mode M). Meant for one smoke, to see that the hand works there.

That screen is where "209 against 263 of 350 unfamiliar requests" comes from. Its hand has a wrist 132 mm wide, which can't hold two roll
drives and can't be built, so the numbers say what a narrow wrist would be worth to the planner and nothing about this hand.

  python -m hardware.hand.reach jobs --out DIR      the same requests with full physics, for the hand that can be built

writes two lists for bodies.trial:one, package 6's scored runner, which takes "body" and "hand" with the parameters of score.run:one:
  hand_350.jsonl   the 350 requests, condition none: three robots, one after the other. The reference robot; the flat forearm with a slim and a broad hand;
                   and the flat forearm with two broad hands. First against third is the forearm and what every printed hand brings
                   (its drive and its toe), third against second the slim hand on one arm.
  hand_dev75.jsonl the unfamiliar half of dev150 for the second robot, all four conditions. The other side is batch base03, controller known:
                   python -m bodies.trial paired --base base03 --batch pkg5-dev75. base03 is the present robot, and both sides count hard hits.
The commit must hold packages 5 and 6, as int-pkg5 does since dd3c728.
"""
import argparse
import json
from pathlib import Path
import time

import numpy as np

from fable import g7

from . import onrobot


TASKS = "cup mug spoon block shelf sink rack".split()          # of fxhw02.json, 50 requests each
PAIR = dict(body="outboard155_flat", hand="cad_pair")
BROADS = dict(PAIR, hand="cad_broad")


def physics():
    """-> {file name: jobs}"""
    from score import sets
    same = dict(controller="known", conditions=["none"])
    asked = sorted((c for t in TASKS for c in rows(t)), key=lambda c: (c["block"], c["index"]))
    dev = [k for k, c in enumerate(sets.read(sets.DEV)["cases"]) if c["cell"] not in sets.FAMILIAR]
    return {"hand_350": [dict(who, set=c["block"], index=c["index"], **same) for c in asked for who in (dict(body="outboard155"), PAIR, BROADS)],
            "hand_dev75": [dict(PAIR, set=sets.DEV, index=k, **dict(same, conditions=["none", "tuned", "mid", "firstbuild"])) for k in dev]}


def rows(task, cells=("room", "both")):
    return [c for c in g7.requests({task}) if c["cell"] in cells]


def plan(p):
    cases, out = rows(p["task"], p.get("cells", ("room", "both"))), []
    with onrobot.installed():
        for case in cases[p["first"]:p["first"] + p["count"]]:
            start = time.perf_counter()
            r = g7.attempt((case, ["M"], dict(variant=p["variant"], plan_only=not p.get("execute")), "pkg5"))[0]
            search = r.get("search") or {}
            out.append(dict(seed=case["seed"], cell=case["cell"], planned=bool(r.get("planned") or r["executed"]), passed=r["passed"],
                            events=r["events"], error=r.get("error"), metrics=r.get("metrics"),
                            plan_s=round(time.perf_counter() - start, 1), search={k: v for k, v in search.items() if k in ("stage", "witness", "tried")}))
    return dict(format="plan/1", source="sim", controller="fable planner", variant=p["variant"], task=p["task"], of=len(cases),
                planned=int(np.sum([r["planned"] for r in out])), n=len(out), runs=out)


def table(lines):
    """Planned requests per hand, on the requests that every hand of the batch has."""
    got = {}
    for line in lines:
        r = line["record"] if line["status"] == "done" else {"runs": []}
        for x in r["runs"]:
            if x["error"]:
                raise ValueError(f"{r['variant']} {r['task']} {x['seed']}: {x['error']}")
            got.setdefault((r["task"], r["variant"]), {})[x["cell"], x["seed"]] = x
    for task in sorted({t for t, _ in got}):
        hands = {v: x for (t, v), x in got.items() if t == task}
        both = set.intersection(*map(set, hands.values()))
        print(f"{task}: {len(both)} requests that all {len(hands)} hands have")
        for name, x in hands.items():
            alone = sum(x[k]["planned"] and not any(o[k]["planned"] for v, o in hands.items() if v != name) for k in both)
            print(f"  {name:18} planned {sum(x[k]['planned'] for k in both)} of {len(both)}, {alone} of them by this hand alone; {len(x)} run so far")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("jobs", "table"))
    ap.add_argument("batch", nargs="?")
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()
    if a.what == "table":
        from simq import store
        return table(store.results(a.batch))
    if not a.out:
        ap.error("jobs needs --out")
    a.out.mkdir(parents=True, exist_ok=True)
    for name, jobs in physics().items():
        (a.out / f"{name}.jsonl").write_text("".join(json.dumps(j) + "\n" for j in jobs))
        print(f"{a.out / name}.jsonl  {len(jobs)} jobs")


if __name__ == "__main__":
    main()
