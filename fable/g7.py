"""Matched evaluation on the frozen G7 requests (public regression set of the Codex checkpoint).

Each request is planned once with the scene known (as in the inherited M and E
modes) and the same program is executed in the requested modes by the
unchanged dynamics and scorer. Development records are written as JSON lines
under ``.local/fable/runs/<batch>/``.
"""
import argparse
import hashlib
import json
import multiprocessing as mp
import os
import shutil
import subprocess
import sys
import time
import traceback
from pathlib import Path

import numpy as np

from robot import home_domain as domain
from robot.ledger import canonical, digest
from scripts.transfer_set import NAMES, inputs

ROOT = Path(os.environ.get("FABLE_ROOT") or Path(__file__).resolve().parents[1])
BOOT = ("import sys, runpy; sys.path.insert(0, sys.argv.pop(1)); "
        "runpy.run_module('fable.g7', run_name='__main__', alter_sys=True)")
KEEP = ("dock_mm dock_deg prior_mm acquired_ms carry_fraction first_loss drift_mm overlap_ms clear_s rise_mm "
        "open_result stroke_mm peak_scrub_N end_mm heading_deg tilt_deg free retreat_mm speed_m_s reach_min_mm "
        "duty_ratio wrist_Nm wrist_N tip_mm wheel_slip_mm interference initial_sha256 final_sha256 "
        "reference_speed_ratio saturated_fraction peak_tilt_deg supported_s delay_ms frames_lost").split()


def requests(tasks=None, cells=None, blocks=range(5)):
    out = []
    for block in blocks:
        z = inputs(block)
        for index, case in enumerate(z["cases"]):
            if tasks and case["task"] not in tasks:
                continue
            if cells and case["cell"] not in cells:
                continue
            out.append(dict(z["common"], **case, block=NAMES[block], index=index))
    return out


def plain(x):
    if isinstance(x, dict):
        return {str(k): plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [plain(v) for v in x]
    if isinstance(x, np.ndarray):
        return x.tolist()
    if isinstance(x, np.generic):
        return x.item()
    return x


def skill_for(case, room, options):
    from . import skills
    return skills.make(case, room, **options)


def usage(prog, step=.02):
    """Joint ranges a planned program really uses, for hardware studies: per arm the least and
    greatest of lift, shoulder, elbow, yaw, pitch, roll; the largest lift difference between
    the arms; the base travel. Read from the commanded program, not from dynamics."""
    try:
        samples = [prog.at(float(t)) for t in np.arange(0., prog.duration, step)]
        q = {tag: np.array([s[1][i] for s in samples]) for i, tag in enumerate("ab")}
        base = np.array([np.ravel(s[2])[0] for s in samples])
        out = {tag: [np.round(q[tag].min(axis=0), 4).tolist(), np.round(q[tag].max(axis=0), 4).tolist()] for tag in "ab"}
        out["lift_gap"] = round(float(np.abs(q["a"][:, 0] - q["b"][:, 0]).max()), 4)
        out["base"] = [round(float(base.min()), 4), round(float(base.max()), 4)]
        return out
    except Exception as error:      # never let bookkeeping cost an attempt
        return {"error": str(error)[:80]}


def control_attempt(job):
    """The unchanged Codex controller on the same requests (matched control)."""
    case, modes, options, batch = job
    os.environ.setdefault("OMP_NUM_THREADS", "1")
    from . import control
    if options.get("variant"):
        case = dict(case, variant=options["variant"])
    out = []
    base = dict(batch=batch, block=case["block"], index=case["index"], source="codex-checkpoint-01")
    for mode in modes:
        run = f"{batch}-{case['block']}-{case['index']:04d}-{mode}"
        try:
            t0 = time.perf_counter()
            rec = control.attempt(case, mode)
            out.append(plain(dict(base, run=run, sim_s=round(time.perf_counter() - t0, 2), **rec)))
        except Exception:
            out.append(plain(dict(base, run=run, controller="codex", task=case["task"], cell=case["cell"],
                                  seed=case["seed"], mode=mode, executed=0, passed=0, events=["error"],
                                  error=traceback.format_exc()[-1500:])))
    return out


def attempt(job):
    case, modes, options, batch = job
    options = dict(options)
    if options.get("variant"):
        case = dict(case, variant=options.pop("variant"))
    if options.get("tied"):
        case = dict(case, tied=bool(options.pop("tied")))
    plan_only = options.pop("plan_only", False)
    # Optional contact-safety limits (``fable/safe.py``): a finished program is re-timed, its
    # path is not changed. Absent by default, so ordinary batches never import the module.
    safe = options.pop("safe", None)
    os.environ.setdefault("OMP_NUM_THREADS", "1")
    from . import execute
    out = []
    base = dict(batch=batch, task=case["task"], cell=case["cell"], seed=case["seed"], block=case["block"],
                index=case["index"], source=os.environ.get("FABLE_SOURCE", "")[:12])
    try:
        if case.get("fxcohort"):
            from . import cohort
            cohort.install(case["fxcohort"])
        room = domain.conditions(dict(case, mode="M"))
        base["room"] = digest(canonical(room).encode())
        t0 = time.perf_counter()
        skill = skill_for(dict(case, mode="M"), room, options)
        prog = skill.plan() if skill is not None else None
        plan_s = time.perf_counter() - t0
        if safe and prog is not None:
            from . import safe as limits
            prog = limits.limit(prog, safe)
        summary = skill.summary() if skill is not None else {}
        info = dict(plan_s=round(plan_s, 3), checks=getattr(getattr(skill, "p", None), "calls", 0),
                    candidates=summary.get("tried", 0), search=summary)
        if prog is not None:
            info["usage"] = usage(prog)
        for mode in modes:
            rec = dict(base, mode=mode, run=f"{batch}-{case['block']}-{case['index']:04d}-{mode}", **info)
            if prog is None:
                rec.update(executed=0, passed=0, screen_mm=None, events=["refused"], supported=skill is not None)
            elif plan_only:
                rec.update(executed=0, passed=0, planned=1, screen_mm=1000. * prog.screen, events=["planned"],
                           notes=prog.notes, duration=prog.duration)
            else:
                c = dict(prog.c, mode=mode)
                prog.c = c
                row = {}
                t1 = time.perf_counter()
                task = execute.run(c, prog, row)
                m = row.get("metrics", {})
                rec.update(executed=1, passed=int(row["outcome"] == "pass"), screen_mm=1000. * prog.screen,
                           events=row["events"], event_s=row.get("event_s"), cause=row.get("cause"),
                           sim_s=round(time.perf_counter() - t1, 2), notes=prog.notes, duration=prog.duration,
                           path_sha256=digest(canonical(plain(prog.recipe())).encode()),
                           assets_sha256=row.get("assets_sha256"),
                           metrics={k: m[k] for k in KEEP if k in m})
                audit = m.get("support_audit")
                if audit:
                    rec["peak_N"] = audit["peak_N"]
                    rec["metrics"]["support_audit"] = audit
            out.append(plain(rec))
    except Exception:
        for mode in modes:
            out.append(plain(dict(base, mode=mode, run=f"{batch}-{case['block']}-{case['index']:04d}-{mode}",
                                  executed=0, passed=0, events=["error"], error=traceback.format_exc()[-1500:])))
    return out


def freeze(out_dir, origin=None):
    """Copy the Fable sources beside the batch and return (path, sha256 of the copied files).

    A batch always executes this copy, so editing the working tree while it runs
    cannot change later attempts, and the digest identifies the code of every row.
    ``origin`` names an earlier batch whose frozen copy is reused instead of the
    working tree, so that several batches (a hardware study) share one source.
    """
    src = out_dir / "src"
    if not src.exists():
        tree = ROOT / "fable" if origin is None else ROOT / ".local" / "fable" / "runs" / origin / "src" / "fable"
        shutil.copytree(tree, src / "fable",
                        ignore=shutil.ignore_patterns("__pycache__", "tests", "evidence", "scenes"))
    h = hashlib.sha256()
    for path in sorted((src / "fable").rglob("*.py")):
        h.update(path.relative_to(src).as_posix().encode() + b"\0" + path.read_bytes() + b"\0")
    return src, h.hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--batch", required=True)
    ap.add_argument("--tasks", default="")
    ap.add_argument("--cells", default="")
    ap.add_argument("--modes", default="M,E")
    ap.add_argument("--blocks", default="0,1,2,3,4")
    ap.add_argument("--workers", type=int, default=12)
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--options", default="{}")
    ap.add_argument("--cohort", default="", help="frozen Fable request set under fable/scenes/ instead of G7")
    ap.add_argument("--controller", default="fable", choices=("fable", "codex"),
                    help="codex runs the unchanged checkpoint controller as the matched control")
    ap.add_argument("--source", default="", help="reuse the frozen source of this earlier batch")
    a = ap.parse_args()
    out_dir = ROOT / ".local" / "fable" / "runs" / a.batch
    out_dir.mkdir(parents=True, exist_ok=True)
    if not os.environ.get("FABLE_SOURCE"):
        src, code = freeze(out_dir, a.source or None)
        env = dict(os.environ, FABLE_ROOT=str(ROOT), FABLE_SOURCE=code)
        argv = sys.argv[1:]
        if a.source:        # the frozen copy may predate this option: do not pass it on
            k = next(i for i, x in enumerate(argv) if x == "--source" or x.startswith("--source="))
            del argv[k:k + (1 if argv[k].startswith("--source=") else 2)]
        sys.exit(subprocess.call([sys.executable, "-c", BOOT, str(src), *argv], env=env, cwd=ROOT))
    tasks, cells = (set(filter(None, x.split(","))) or None for x in (a.tasks, a.cells))
    scenes = None
    if a.cohort:
        from . import cohort
        reqs = cohort.requests(a.cohort, tasks, cells)
        scenes = cohort.sha256(a.cohort)
    else:
        reqs = requests(tasks, cells, [int(b) for b in a.blocks.split(",")])
    if a.limit:
        reqs = reqs[:a.limit]
    done = set()
    path = out_dir / "runs.jsonl"
    if path.exists():
        for line in path.read_text().splitlines():
            r = json.loads(line)
            done.add((r["block"], r["index"], r["mode"]))
    modes = a.modes.split(",")
    options = json.loads(a.options)
    jobs = []
    for case in reqs:
        todo = [m for m in modes if (case["block"], case["index"], m) not in done]
        if todo:
            jobs.append((case, todo, options, a.batch))
    rev = subprocess.run(["git", "rev-parse", "HEAD"], capture_output=True, text=True, cwd=ROOT).stdout.strip()
    dirty = bool(subprocess.run(["git", "status", "--porcelain", "--", "fable", "robot"], capture_output=True,
                                text=True, cwd=ROOT).stdout.strip())
    (out_dir / "config.json").write_text(json.dumps(dict(batch=a.batch, revision=rev, dirty=dirty, args=vars(a),
                                                          requests=len(reqs), scenes_sha256=scenes,
                                                          source_sha256=os.environ["FABLE_SOURCE"]), indent=1))
    t0 = time.time()
    n = passed = 0
    with mp.get_context("spawn").Pool(a.workers, maxtasksperchild=8) as pool, path.open("a") as stream:
        for records in pool.imap_unordered(control_attempt if a.controller == "codex" else attempt, jobs):
            for r in records:
                stream.write(json.dumps(r) + "\n")
                n += 1
                passed += r["passed"]
            stream.flush()
            if n % 20 < len(records):
                print(f"{n} records, {passed} passed, {time.time() - t0:.0f} s", flush=True)
    print(f"done {n} records, {passed} passed, {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
