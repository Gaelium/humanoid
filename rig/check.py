"""Runs one request on two steppers and compares every number and bit. Entry points for simq.

    python -m rig.check jobs [--conditions base,firstbuild] > jobs.jsonl     the homesone requests of the error test
    python -m simq submit --batch NAME --track pkg1 --entry rig.check:both --jobs jobs.jsonl
    python -m rig.check report NAME
    python -m rig.check jobs --mixed 12 > jobs.jsonl      familiar and unfamiliar rooms, 3 pairs per job, entry rig.check:pack

``both`` plans once and runs the reference and the compiled stepper on the same program. ``timed`` runs
one stepper the way a scoring job does, for runs per minute. Planner, player and injected errors are those
of score.reproduce.
"""
import argparse
import copy
import csv
import hashlib
import json
from pathlib import Path
import sys
import time
import traceback

import numpy as np

from simq.parts import keep

CSV = Path(__file__).resolve().parents[1] / "score" / "error_test_runs.csv"


def planned(p, fast=False):
    """-> (program or None when the planner refuses, room, seed) of a request. fast: rig.planner, the same programs sooner."""
    from fable import g7
    from robot import home_domain as domain
    case, = [r for r in g7.requests([p["task"]], [p["cell"]]) if (r["block"], r["index"]) == (p["block"], p["index"])]
    room = domain.conditions(dict(case, mode="M"))
    skill = g7.skill_for(dict(case, mode="M"), room, {})
    if fast and skill is not None:
        from . import planner
        planner.accelerate(skill)
    prog = skill.plan() if skill is not None else None
    if prog is not None:
        prog.c = dict(prog.c, mode="A")
    return prog, room, case["seed"]


def injected(room, seed, condition):
    """Keyword arguments of G7Robot for a condition of error_test_runs.csv."""
    from score import error_injection as inj
    e = inj.CONDITIONS[condition]
    world, _ = inj.world_of(room, e, seed)
    zero = np.random.default_rng([seed, 4242]).uniform(-1., 1., 12) * e.get("zero", 0) * 1e-3
    return dict(world=world, zero=zero, play=e["play"] * 1e-3 if e.get("play") else None)


def prepare(p):
    """Both for a row like those of error_test_runs.csv."""
    prog, room, seed = planned(p)
    return (None, {}) if prog is None else (prog, injected(room, seed, p["condition"]))


def execute(prog, setup, stepper, observers=(), touch=None):
    """One run. ``touch(robot, player)`` may add timers. Returns (robot, row, seconds in the loop)."""
    from rig import g7 as sim, legacy, play
    prog = copy.deepcopy(prog)
    robot = sim.G7Robot(prog.c, prog, stepper=stepper, observers=observers, **setup)
    player = legacy.LegacyPlayer(prog, robot.spec, robot.kin)
    player.robot = robot
    if touch:
        touch(robot, player)
    t = time.perf_counter()
    play.run(robot, player)
    loop = time.perf_counter() - t
    return robot, robot.score(), loop


def state(v, m):
    h = hashlib.sha256()
    for x in ([v.time], v.qpos, v.qvel, v.act, v.ctrl, v.qacc_warmstart, m.dof_frictionloss):
        h.update(np.asarray(x, dtype="<f8").tobytes())
    return h.hexdigest()


class Trace:
    """State hash at every 5 ms tick, to find the first tick where two runs part."""
    def __init__(self):
        self.rows = []

    def __call__(self, robot, *_):
        self.rows.append(state(robot.v, robot.m)[:16])


def differences(a, b, path=""):
    """Every leaf where two plain structures differ in value, type or key order."""
    if isinstance(a, dict) and isinstance(b, dict):
        if list(a) != list(b):
            return [f"{path}: keys {list(a)} | {list(b)}"]
        return [d for k in a for d in differences(a[k], b[k], f"{path}.{k}")]
    if isinstance(a, list) and isinstance(b, list):
        if len(a) != len(b):
            return [f"{path}: length {len(a)} | {len(b)}"]
        return [d for k, (x, y) in enumerate(zip(a, b)) for d in differences(x, y, f"{path}[{k}]")]
    # repr separates 0.0 from -0.0 and 1 from 1.0, and makes nan equal to itself
    return [] if type(a) is type(b) and repr(a) == repr(b) else [f"{path}: {a!r} | {b!r}"]


def both(p):
    """Request p on both steppers, in the order given by its index. ``same`` is the verdict."""
    from fable import g7
    from rig import g7 as sim, kernel
    t = time.perf_counter()
    prog, setup = prepare(p)
    plan_s = time.perf_counter() - t
    if prog is None:
        return dict(p, refused=True, plan_s=round(plan_s, 3))
    out = {}
    order = (sim.PythonStepper, kernel.CStepper)
    for make in order if p["index"] % 2 else order[::-1]:
        trace = Trace()
        t = time.perf_counter()
        robot, row, loop = execute(prog, setup, make, (trace,))
        out["python" if make is sim.PythonStepper else "c"] = dict(
            name=robot.stepper.name, sim_s=time.perf_counter() - t, loop_s=loop, row=g7.plain(row), trace=trace.rows,
            final=state(robot.v, robot.m), steps=robot.i, wrist=[hashlib.sha256(np.ascontiguousarray(x[:, :robot.wrist.n]).tobytes()).hexdigest()
                                                               for x in (robot.wrist.data, robot.wrist.drive.data)])
    a, b = out["python"], out["c"]
    diff = [d for k in ("row", "wrist", "final", "steps") for d in differences(a[k], b[k], k)]
    first = next((k for k, (x, y) in enumerate(zip(a["trace"], b["trace"])) if x != y), None)
    m = a["row"]["metrics"]
    return dict(p, same=not diff and first is None and a["trace"] == b["trace"], stepper=b["name"], differences=diff[:20],
                n_differences=len(diff), first_tick=first, leaves=leaves(a["row"]), passed=[int(x["row"]["outcome"] == "pass") for x in (a, b)],
                events=a["row"]["events"], end_mm=m.get("end_mm"), final_sha256=[x["row"]["metrics"].get("final_sha256") for x in (a, b)],
                metrics_sha256=[hashlib.sha256(json.dumps(x["row"]).encode()).hexdigest() for x in (a, b)], steps=a["steps"],
                plan_s=round(plan_s, 3), sim_s=[round(x["sim_s"], 3) for x in (a, b)], loop_s=[round(x["loop_s"], 3) for x in (a, b)])


def pack(p):
    """Several pairs in one job, p["pairs"]. A pair that fails has its traceback, and the others go on."""
    out = []
    for case in p["pairs"]:
        try:
            r = both(case)
        except Exception:
            r = dict(case, same=False, stepper="failed", error=traceback.format_exc()[-3000:])
        out.append(keep(r))                         # not lost if the job dies later
    return dict(pairs=out)


def leaves(x):
    return sum(map(leaves, x.values() if isinstance(x, dict) else x)) if isinstance(x, (dict, list)) else 1


def timed(p):
    """One scoring run on p["stepper"] with planning, for runs per minute."""
    from rig import g7 as sim, kernel
    t = time.perf_counter()
    prog, setup = prepare(p)
    plan_s = time.perf_counter() - t
    if prog is None:
        return dict(p, refused=True, plan_s=round(plan_s, 3))
    t = time.perf_counter()
    robot, row, loop = execute(prog, setup, dict(python=sim.PythonStepper, c=kernel.CStepper)[p["stepper"]])
    return dict(p, passed=int(row["outcome"] == "pass"), events=row["events"], stepper=robot.stepper.name, steps=robot.i,
                end_mm=float(row["metrics"].get("end_mm", np.nan)), final_sha256=row["metrics"].get("final_sha256"),
                plan_s=round(plan_s, 3), sim_s=round(time.perf_counter() - t, 3), loop_s=round(loop, 3))


def rows(conditions=("base", "firstbuild"), block="homesone"):
    with open(CSV) as f:
        return [dict(task=r["task"], cell=r["cell"], condition=r["condition"], block=r["block"], index=int(r["index"]))
                for r in csv.DictReader(f) if r["block"] == block and r["condition"] in conditions]


def mixed(n):
    """Pairs of homesone in turns of familiar and unfamiliar rooms, tasks and conditions."""
    from fable import g7
    conditions = ("base", "firstbuild", "mid", "play15", "zero10", "mu50", "pos10")
    todo = [r for r in g7.requests() if r["block"] == "homesone"]
    tasks, cells = sorted({r["task"] for r in todo}), ("same", "item", "room", "both")
    for k in range(n):
        want = tasks[k % len(tasks)], cells[(k + k // len(tasks)) % 4]
        yield next(dict(task=r["task"], cell=r["cell"], condition=conditions[k % len(conditions)], block=r["block"], index=r["index"])
                   for r in todo if (r["task"], r["cell"]) == want)


def single(lines):
    """A line per pair for the jobs of ``pack``, also of a job that died after some of them."""
    for x in lines:
        found = x["record"]["pairs"] if x["status"] == "done" and "pairs" in x["record"] else x.get("parts") or []
        yield from (dict(x, status="error" if "error" in r else "done", record=r, params=r, error=r.get("error")) for r in found)
        if not found or x["status"] != "done":
            yield x


def report(name):
    from simq import store
    lines = list(single(store.results(name)))
    refused = [x for x in lines if x["status"] == "done" and x["record"].get("refused")]
    lines = [x for x in lines if x not in refused]
    print(f"{len(refused)} refused by the planner")
    done = [x["record"] for x in lines if x["status"] == "done"]
    for x in lines:
        if x["status"] != "done":
            print("NOT DONE", x["params"], (x.get("error") or "")[-300:])
    if done and "same" in done[0]:
        for r in done:
            if not r["same"] or r["stepper"] != "c":
                print("DIFFERS" if not r["same"] else "FELL BACK", r["task"], r["cell"], r["condition"], r["index"], r["stepper"],
                      "tick", r["first_tick"], r["differences"][:3])
        a, b = (sum(r["sim_s"][k] for r in done) for k in (0, 1))
        print(f"identical {sum(r['same'] for r in done)} of {len(done)} done, {len(lines)} finished; "
              f"{sum(r['leaves'] for r in done)} values compared; python {a:.0f} s, compiled {b:.0f} s, {a / b:.2f}x")
    else:
        for s in sorted({r["stepper"] for r in done}):
            z = [x for x in lines if x["status"] == "done" and x["record"]["stepper"] == s]
            wall, sim, plan = (sum(f(x) for x in z) for f in (lambda x: x["wall_s"], lambda x: x["record"]["sim_s"], lambda x: x["record"]["plan_s"]))
            print(f"{s}: {len(z)} runs, {60 * len(z) / wall:.2f} runs/min; {wall / len(z):.2f} s per run "
                  f"(simulation {sim / len(z):.2f}, planning {plan / len(z):.2f}); 300 runs {300 * wall / len(z) / 60:.1f} min on one worker")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="do", required=True)
    j = sub.add_parser("jobs")
    j.add_argument("--conditions", default="base,firstbuild")
    j.add_argument("--mixed", type=int, default=0, metavar="N", help="instead: N pairs in all four kinds of room, for the entry rig.check:pack")
    j.add_argument("--pack", type=int, default=3, help="pairs per job with --mixed")
    j.add_argument("--steppers", default="", help="e.g. python,c for the entry rig.check:timed")
    sub.add_parser("report").add_argument("batch")
    a = ap.parse_args()
    if a.do == "report":
        sys.exit(report(a.batch))
    if a.mixed:
        pairs = list(mixed(a.mixed))
        for k in range(0, len(pairs), a.pack):
            print(json.dumps(dict(pairs=pairs[k:k + a.pack])))
        sys.exit()
    for r in rows(a.conditions.split(",")):
        for s in filter(None, a.steppers.split(",")) if a.steppers else [None]:
            print(json.dumps(dict(r, stepper=s) if s else r))
