"""Reruns rows of error_test_runs.csv through the shared interface and compares them.

    python -m score.reproduce jobs > jobs.jsonl
    python -m simq submit --batch NAME --track pkg1 --entry score.reproduce:one --jobs jobs.jsonl
    python -m score.reproduce compare NAME

error_injection.py and error_test_runs.csv are the owner's files, copied unchanged on 22 December 2026.
"""
from collections import Counter
import copy
import csv
import json
from pathlib import Path
import sys
import time

import numpy as np

HERE = Path(__file__).resolve().parent


def rows():
    with open(HERE / "error_test_runs.csv") as f:
        return list(csv.DictReader(f))


def one(p):
    from fable import g7
    from rig import g7 as sim, legacy, play
    from robot import home_domain as domain
    from . import error_injection as inj
    case, = [r for r in g7.requests([p["task"]], [p["cell"]]) if (r["block"], r["index"]) == (p["block"], p["index"])]
    t = time.perf_counter()
    room = domain.conditions(dict(case, mode="M"))
    prog = g7.skill_for(dict(case, mode="M"), room, {}).plan()
    plan_s = time.perf_counter() - t
    e, seed = inj.CONDITIONS[p["condition"]], case["seed"]
    prog = copy.deepcopy(prog)
    prog.c = dict(prog.c, mode="A")
    world, _ = inj.world_of(room, e, seed)
    zero = np.random.default_rng([seed, 4242]).uniform(-1., 1., 12) * e.get("zero", 0) * 1e-3
    t = time.perf_counter()
    robot = sim.G7Robot(prog.c, prog, world=world, zero=zero, play=e["play"] * 1e-3 if e.get("play") else None,
                        stepper=sim.STEPPERS[p.get("stepper", "python")], held=False)      # the start those rows had
    player = legacy.LegacyPlayer(prog, robot.spec, robot.kin)
    player.robot = robot
    play.run(robot, player)
    row = robot.score()
    m = row["metrics"]
    return dict(p, passed=int(row["outcome"] == "pass"), events=row["events"], end_mm=g7.plain(m.get("end_mm")),
                drift_mm=g7.plain(m.get("drift_mm")), final_sha256=m.get("final_sha256"), stepper=robot.stepper.name,
                plan_s=round(plan_s, 2), sim_s=round(time.perf_counter() - t, 2), steps=robot.i)


def compare(name):
    from simq import store
    old = {(r["task"], r["cell"], r["condition"], r["block"], r["index"]): r for r in rows()}
    same = n = 0
    worst, steppers = 0., Counter()
    for line in store.results(name):
        r = line["record"]
        if line["status"] != "done":
            print("NOT DONE", line["params"], line.get("error", "")[-200:])
            continue
        o = old[(r["task"], r["cell"], r["condition"], r["block"], str(r["index"]))]
        n += 1
        steppers[r.get("stepper", "not recorded")] += 1
        ok = r["passed"] == int(o["strict_pass"])
        same += ok
        events = " ".join(r["events"])
        if o["end_mm"] and r["end_mm"] is not None:
            worst = max(worst, abs(float(o["end_mm"]) - r["end_mm"]))
        if not ok or set(events.split()) != set(o["events"].replace(";", " ").replace("|", " ").split()):
            print("DIFFERS" if not ok else "events", r["task"], r["cell"], r["condition"], r["index"], "now", r["passed"], events,
                  "| csv", o["strict_pass"], o["events"])
    print(f"same verdict {same} of {n} ({len(old)} rows in the CSV); largest end-position difference {worst:.4g} mm; "
          f"stepper {dict(steppers)}")


if __name__ == "__main__":
    if sys.argv[1] == "jobs":
        for r in rows():
            print(json.dumps(dict(task=r["task"], cell=r["cell"], condition=r["condition"], block=r["block"], index=int(r["index"]))))
    else:
        compare(sys.argv[2])
