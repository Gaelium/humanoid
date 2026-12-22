"""Batches of whole dishwasher cycles without the outboard door bracket (``fable.skills_dish``).

    python -m fable.dish_batch --batch fxdish01 --set check --count 20 --modes M,E --workers 4
    python -m fable.dish_batch --batch fxdish02 --set wide --count 24 --modes M,E --workers 4
    python -m fable.dish_batch --batch fxdish03 --set check --count 20 --modes M --control bracket
    python -m fable.dish_batch --report fxdish01            # compact summary to fable/evidence/

Like ``fable.g7`` the batch copies ``fable/`` beside itself and runs the copy (``g7.freeze``),
so a batch name identifies one source. Rows stay under ``.local/fable/runs/<batch>/``.

Request sets (all development data):

* ``check``: the first ``count`` cases, in file order, of the checkpoint's own variation sets
  ``scenes/loadcheck.json`` and ``scenes/unloadcheck.json``; every row is paired with the frozen
  checkpoint row of the same task, seed and mode (``evidence/runs/*check.000N.jsonl``), which was
  run on the belt body with the door bracket.
* ``wide``: ``wide_cases``: a wider variation of the same model drawn from fixed seeds.
* ``edge``: ``edge_cases``: one door parameter at a time far outside those ranges; run with
  ``--control 'door:{"stages": ["dooropen", "doorclose"]}'`` these are door-only partial
  sequences (the unchanged ``final`` gate then always reports the plate as not moved).

``--control bracket`` runs the unchanged inherited controller with the bracket on the hardware
of this study (the hardware-only control). ``--options`` adds keys to every request (for
example ``{"saddle": 0}`` for the plain pin tray without the V insert).
"""
import argparse
import hashlib
import json
import math
import multiprocessing as mp
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np

ROOT = Path(os.environ.get("FABLE_ROOT") or Path(__file__).resolve().parents[1])
BOOT = ("import sys, runpy; sys.path.insert(0, sys.argv.pop(1)); "
        "runpy.run_module('fable.dish_batch', run_name='__main__', alter_sys=True)")
STAGES = ("dooropen", "rackout", "transfer", "rackin", "doorclose")
KEEP = ("tip_mm static_mm wrist_Nm wrist_N reach_min_mm duty_ratio duration_s peak_panel_rps peak_rack_mps "
        "wheel_slip_mm reference_speed_ratio max_descent_mps limit_excess hard_stop_excess slip_mm latched seated "
        "touch_loss_ms interference final_mm delay_ms frames_lost").split()
# The limits the inherited gates use (robot/monitor.py, robot/cycle.py), for the report.
LIMITS = dict(tip_mm=">= 30", peak_panel_rps="<= 0.5", peak_rack_mps="<= 0.25", max_descent_mps="<= 0.12",
              duration_s="<= 150", drift_mm="<= 15 (hand to rail centre while holding)",
              housing_mm=">= 5", door_end_deg="within 3 of open, 1 of shut")
# Wider variation: (low, high) of the uniform draw. The checkpoint's own ranges in comments.
WIDE = dict(spring=(8.2, 10.7),         # door spring N m/rad            (9.75 .. 10.24)
            hinge_drag=(.35, 1.0),      # door hinge dry friction N m    (0.65 fixed)
            latch=(6., 16.),            # latch force N                  (9.0 .. 12.0)
            drag=(3., 18.),             # rack dry friction N            (4.0 .. 15.9)
            mu=(.12, .35),              # plate friction                 (0.153 .. 0.300)
            mass=(.20, .80),            # plate kg                       (0.25 or 0.6)
            radius=(.105, .125),        # plate m                        (0.11 or 0.12)
            dx=(-.006, .006),           # plate offset on the tray m     (+-0.004)
            dy=(-.0045, .0045))         # plate offset on the tray m     (+-0.003)


def check_cases(count, tasks=("load", "unload")):
    from robot.run import expand
    out = []
    for task in tasks:
        cases = expand(json.loads((ROOT / "scenes" / f"{task}check.json").read_text()))
        seeds = []
        for c in cases:
            if c["seed"] not in seeds:
                seeds.append(c["seed"])
        keep = set(seeds[:count])
        out += [dict(c, mode=None) for c in cases if c["mode"] == "M" and c["seed"] in keep]
    return out


def wide_cases(count, first=31000):
    """``count`` load requests, then ``count`` unload requests, of the wider variation. A spring
    above about 10.8 N m/rad would lift the 6 kg door off its open stop (gravity 17.0 N m at
    horizontal against spring * pi/2), which no controller can score, so the range stops there.
    The inherited model has no parameter for the appliance's position or yaw."""
    from robot.run import expand
    out = []
    for k, task in enumerate(("load", "unload")):
        base = dict(expand(json.loads((ROOT / "scenes" / f"{task}check.json").read_text()))[0])
        for i in range(count):
            seed = first + 1000 * k + i
            r = np.random.default_rng([seed, 4711])
            c = dict(base, seed=seed, mode=None)
            for key, (lo, hi) in WIDE.items():
                c[key] = round(float(r.uniform(lo, hi)), 7)
            c["thickness"] = .010 if c["radius"] < .115 else .012
            out.append(c)
    return out


# One factor at a time away from loadcheck case 0 (spring 9.81, latch 9.63, hinge friction 0.65,
# damping 2.2, panel 6 kg), far outside the declared ranges, to find where the door method breaks.
EDGE = (dict(spring=7.0), dict(spring=6.0), dict(spring=5.0), dict(spring=11.0),
        dict(latch=20.), dict(latch=30.), dict(latch=45.),
        dict(hinge_drag=1.5), dict(hinge_drag=2.5),
        dict(panel_kg=7.5), dict(panel_kg=9.0), dict(damping=6.0))


def edge_cases(first=33000):
    from robot.run import expand
    base = dict(expand(json.loads((ROOT / "scenes" / "loadcheck.json").read_text()))[0])
    return [dict(base, seed=first + i, mode=None, **change) for i, change in enumerate(EDGE)]


def partial(row, windows):
    """Stages completed in order before the first failing event. An event named after a stage
    belongs to it; any other event belongs to the stage or transit running at its time."""
    events = row.get("event_s") or {}
    first = min(events.values()) if events else math.inf
    done = []
    for name, start, end in windows:
        if name not in STAGES:
            continue
        own = [t for e, t in events.items() if e.startswith(name + "_")]
        if end > first + 1e-9 or own:
            break
        done.append(name)
    return done


def attempt(job):
    case, mode, control, options = job
    from robot import cycle
    from robot.run import clean
    from . import skills_dish as sd
    c = dict(case, mode=mode, **options)
    row, fx, windows = {}, {}, []
    t0 = time.time()
    try:
        if control == "bracket":
            c = dict(sd.setup(c), extension=True)
            cycle.solve(c, row)
            plan, total = cycle.program(c)[:2]
            windows = [(s.name, s.start, s.start + s.path.duration) for s in plan]
        else:
            c = sd.setup(c)
            ref = sd.solve(c, row, **(json.loads(control[5:]) if control.startswith("door:") else {}))
            fx = row.pop("fx", {})
            if ref.latest:
                windows = [(s.name, s.start, s.start + s.path.duration) for s in ref.latest]
    except Exception as error:      # recorded, never retried
        row.update(outcome="fail", cause="error", events=["error"], event_s={"error": 0.}, metrics={},
                   error=f"{type(error).__name__}: {error}")
    row = clean(row)
    m = row.get("metrics") or {}
    stages = m.get("stages") or {}
    out = dict(task=c["task"], seed=c["seed"], mode=mode, control=control or "free",
               outcome=row.get("outcome"), cause=row.get("cause"), events=row.get("events"),
               event_s=row.get("event_s"), error=row.get("error"),
               completed=partial(row if not control.startswith("door:") else
                                 dict(event_s={e: t for e, t in (row.get("event_s") or {}).items() if e != "final"}),
                                 windows) if row.get("events") != ["refused"] else [],
               metrics={k: m[k] for k in KEEP if k in m},
               stages={k: {x: v[x] for x in ("acquired", "placed", "error", "separation_mm") if x in v}
                       for k, v in stages.items()},
               fx=fx, wall_s=round(time.time() - t0, 1),
               request={k: c[k] for k in ("spring", "hinge_drag", "latch", "drag", "mu", "mass", "radius",
                                          "thickness", "dx", "dy", "saddle", "design", "extension",
                                          "panel_kg", "damping")
                        if k in c})
    return out


def wilson(k, n, z=1.959964):
    if not n:
        return [0., 1.]
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return [round(max(0., c - h), 4), round(min(1., c + h), 4)]


def frozen_rows():
    """Outcome and metrics of the checkpoint's own rows: (task, seed, mode) -> row."""
    out = {}
    for task in ("load", "unload"):
        for path in sorted((ROOT / "evidence" / "runs").glob(f"{task}check.000*.jsonl")):
            for line in path.read_text().splitlines():
                r = json.loads(line)
                out[task, r["seed"], r["mode"]] = r
    return out


def report(batch):
    """Compact tracked summary of one batch (no paths, no per-step data)."""
    out_dir = ROOT / ".local" / "fable" / "runs" / batch
    rows = [json.loads(x) for x in (out_dir / "runs.jsonl").read_text().splitlines()]
    config = json.loads((out_dir / "config.json").read_text())
    frozen = frozen_rows()
    cells = {}
    for task in ("load", "unload"):
        for mode in ("M", "E", "A"):
            part = [r for r in rows if r["task"] == task and r["mode"] == mode]
            if not part:
                continue
            ok = [r for r in part if r["outcome"] == "pass"]
            events = {}
            for r in part:
                for e in r["events"] or []:
                    events[e] = events.get(e, 0) + 1
            done = {s: sum(s in r["completed"] for r in part) for s in STAGES}
            extreme = {}
            for key, pick in (("tip_mm", min), ("wrist_Nm", max), ("wrist_N", max), ("peak_panel_rps", max),
                              ("peak_rack_mps", max), ("duty_ratio", max), ("duration_s", max),
                              ("max_descent_mps", max), ("reach_min_mm", min)):
                values = [r["metrics"][key] for r in part if r["metrics"].get(key) is not None]
                if values:
                    extreme[key] = dict(worst=round(pick(values), 3), median=round(float(np.median(values)), 3))
            for key in ("door_clearance_mm", "trim_mm"):
                values = [r["fx"][key] for r in part if r.get("fx", {}).get(key) is not None]
                if values:
                    extreme[key] = dict(min=round(min(values), 2), max=round(max(values), 2))
            pair = dict(both=0, frozen_only=0, new_only=0, neither=0, unpaired=0)
            base = {}
            for r in part:
                f = frozen.get((task, r["seed"], mode))
                if f is None:
                    pair["unpaired"] += 1
                    continue
                a, b = f["outcome"] == "pass", r["outcome"] == "pass"
                pair["both" if a and b else "frozen_only" if a else "new_only" if b else "neither"] += 1
                for key, pick in (("tip_mm", min), ("wrist_Nm", max), ("wrist_N", max), ("peak_panel_rps", max),
                                  ("duration_s", max)):
                    base.setdefault(key, []).append(f["metrics"][key])
            door_only = [r for r in part if r["control"].startswith("door:")]
            cells[f"{task}/{mode}"] = dict(
                attempts=len(part), complete=len(ok), wilson95=wilson(len(ok), len(part)),
                door_only_attempts=len(door_only),
                door_only_both_stages=sum(r["completed"] == ["dooropen", "doorclose"] for r in door_only),
                refused=sum(r["events"] == ["refused"] for r in part), events=events,
                stages_completed_in_order=done, metrics=extreme, paired_with_checkpoint=pair,
                checkpoint_same_seeds={k: dict(worst=round((min if k == "tip_mm" else max)(v), 3),
                                               median=round(float(np.median(v)), 3)) for k, v in base.items()},
                failures=[dict(seed=r["seed"], events=r["events"], event_s=r["event_s"], completed=r["completed"],
                               error=r.get("error"), request=r["request"]) for r in part if r["outcome"] != "pass"])
    summary = dict(name=batch, config=config, limits=LIMITS, cells=cells,
                   note=("Development data. Evidence class M or E as labelled; simulation only. 'complete' is a "
                         "whole cycle passing every unchanged inherited gate; 'stages_completed_in_order' counts "
                         "partial sequences. Checkpoint rows used the belt body with the manual door bracket."))
    path = ROOT / "fable" / "evidence" / f"{batch}.json"
    path.write_text(json.dumps(summary, indent=1, sort_keys=True) + "\n")
    return summary


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--batch")
    ap.add_argument("--set", default="check", choices=("check", "wide", "edge"))
    ap.add_argument("--tasks", default="load,unload")
    ap.add_argument("--count", type=int, default=20)
    ap.add_argument("--modes", default="M,E")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--control", default="", help="'bracket': inherited controller and bracket on this hardware; "
                                                  "'door:{json}': options of skills_dish.Reference")
    ap.add_argument("--options", default="{}")
    ap.add_argument("--report", default="")
    a = ap.parse_args()
    if a.report:
        s = report(a.report)
        for cell, v in s["cells"].items():
            print(cell, f"{v['complete']}/{v['attempts']}", v["wilson95"], v["events"], v["paired_with_checkpoint"])
        return
    out_dir = ROOT / ".local" / "fable" / "runs" / a.batch
    out_dir.mkdir(parents=True, exist_ok=True)
    if not os.environ.get("FABLE_SOURCE"):
        from .g7 import freeze
        src, code = freeze(out_dir)
        env = dict(os.environ, FABLE_ROOT=str(ROOT), FABLE_SOURCE=code)
        sys.exit(subprocess.call([sys.executable, "-c", BOOT, str(src), *sys.argv[1:]], env=env, cwd=ROOT))
    tasks = a.tasks.split(",")
    cases = check_cases(a.count) if a.set == "check" else wide_cases(a.count) if a.set == "wide" else edge_cases()
    cases = [c for c in cases if c["task"] in tasks]
    path = out_dir / "runs.jsonl"
    done = set()
    if path.exists():
        for line in path.read_text().splitlines():
            r = json.loads(line)
            done.add((r["task"], r["seed"], r["mode"]))
    options = json.loads(a.options)
    jobs = [(c, mode, a.control, options) for c in cases for mode in a.modes.split(",")
            if (c["task"], c["seed"], mode) not in done]
    rev = subprocess.run(["git", "rev-parse", "HEAD"], capture_output=True, text=True, cwd=ROOT).stdout.strip()
    requests = hashlib.sha256(json.dumps(cases, sort_keys=True).encode()).hexdigest()
    (out_dir / "config.json").write_text(json.dumps(dict(
        batch=a.batch, revision=rev, args={k: v for k, v in vars(a).items() if k != "report"},
        requests=len(cases), requests_sha256=requests, source_sha256=os.environ["FABLE_SOURCE"]), indent=1))
    (out_dir / "requests.json").write_text(json.dumps(cases, indent=1))
    t0, n, passed = time.time(), 0, 0
    with mp.get_context("spawn").Pool(a.workers, maxtasksperchild=4) as pool, path.open("a") as stream:
        for r in pool.imap_unordered(attempt, jobs):
            stream.write(json.dumps(r, sort_keys=True) + "\n")
            stream.flush()
            n += 1
            passed += r["outcome"] == "pass"
            print(f"{n}/{len(jobs)} {r['task']} {r['seed']} {r['mode']} {r['outcome']} {r['events']} "
                  f"{r['wall_s']}s  ({passed} pass, {time.time() - t0:.0f}s)", flush=True)


if __name__ == "__main__":
    main()
