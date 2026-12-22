"""Varied floor-tool requests, a frozen-source batch runner and the compact tracked summary.

    python -m fable.floor.batch --batch fxfloor01 --n 30 --tools stick,swiffer --modes M,E --workers 3
    python -m fable.floor.batch --summarize fxfloor01

Rows go to ``.local/fable/runs/<batch>/runs.jsonl``; the summary to ``fable/evidence/<batch>.json``.
"""
import argparse
import hashlib
import json
import multiprocessing as mp
import os
import subprocess
import sys
import time
import traceback
from collections import Counter
from pathlib import Path

import numpy as np

ROOT = Path(os.environ.get("FABLE_ROOT") or Path(__file__).resolve().parents[2])
BOOT = ("import sys, runpy; sys.path.insert(0, sys.argv.pop(1)); "
        "runpy.run_module('fable.floor.batch', run_name='__main__', alter_sys=True)")
RANGES = dict(
    common=dict(wall_y=(1.35, 1.60), tool_x=(-.10, .30), tool_d=(.16, .26), tool_yaw=(-.15, .15), tire=(.50, .70),
                seam_x=(1.35, 1.60), patch_y=(-.20, .20), leg_dx=(-.10, .25), leg_gap=(.025, .040), mu=(.65, .87)),
    stick=dict(mu_head=(.10, .30), resistance=(1., 5.), rise=(.002, .006), diameter=(.028, .036),
               head_kg=(1.44, 1.66), pole_kg=(1.53, 1.77)),
    swiffer=dict(mu_head=(.15, .45), resistance=(1., 4.), rise=(.002, .006), diameter=(.020, .025),
                 head_kg=(.30, .35), pole_kg=(.35, .42)),
)


def draw(tool, seed, ranges=RANGES):
    """One request from the declared ranges. The seed fixes every varied quantity."""
    from . import model
    r = np.random.default_rng([seed, 7741])
    kw = dict(tool=tool, seed=int(seed))
    for name, (a, b) in sorted({**ranges["common"], **ranges[tool]}.items()):
        kw[name] = round(float(r.uniform(a, b)), 5)
    kw["leg_side"] = int(r.choice([-1, 1]))
    return model.request(**kw)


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


def attempt(job):
    q, batch, extra = job
    os.environ.setdefault("OMP_NUM_THREADS", "1")
    from . import run
    q = dict(q, **extra)
    base = dict(batch=batch, run=f"{batch}-{q['tool']}-{q['seed']}-{q['mode']}", request=q,
                source=os.environ.get("FABLE_SOURCE", "")[:12])
    try:
        return plain(dict(base, **run.execute(q)))
    except Exception:
        return plain(dict(base, tool=q["tool"], mode=q["mode"], seed=q["seed"], stage="error", complete=0, executed=0,
                          events=["error"], error=traceback.format_exc()[-2000:]))


def freeze(out_dir):
    from fable import g7
    return g7.freeze(out_dir)


def core_hash(folder):
    """SHA-256 of the modules that decide a floor cycle (scene, base law, reference, scoring).

    The batch-wide ``source_sha256`` covers all of ``fable/``, which other work changes."""
    h = hashlib.sha256()
    for name in ("model.py", "drive.py", "cycle.py", "run.py"):
        h.update((Path(folder) / name).read_bytes())
    return h.hexdigest()


def summarize(batch):
    from .run import wilson, STAGES, GATES, NEAR
    path = ROOT / ".local" / "fable" / "runs" / batch
    rows = [json.loads(line) for line in (path / "runs.jsonl").read_text().splitlines()]
    config = json.loads((path / "config.json").read_text())
    cells = {}
    for tool in sorted({r["tool"] for r in rows}):
        for mode in sorted({r["mode"] for r in rows}, reverse=True):
            sel = [r for r in rows if r["tool"] == tool and r["mode"] == mode]
            if not sel:
                continue
            n = len(sel)
            done = sum(r["complete"] for r in sel)
            ran = [r for r in sel if r.get("executed")]
            stage = Counter(r["stage"] for r in sel)
            reached = {s: sum(STAGES.index(r["stage"]) >= i for r in sel if r["stage"] in STAGES) for i, s in enumerate(STAGES) if i >= 2}
            gates = Counter(k for r in ran for k, ok in r.get("gates", {}).items() if not ok)
            events = Counter(e for r in sel for e in r.get("events", []))
            def worst(key, f):
                vals = [r["metrics"][key] for r in ran if "metrics" in r]
                return round(float(f(vals)), 4) if vals else None
            lo, hi = wilson(done, n)
            cells[f"{tool}/{mode}"] = dict(
                requests=n, complete=done, wilson95=[round(lo, 4), round(hi, 4)], refused=stage.get("refused", 0),
                errors=stage.get("error", 0), stage_reached_at_least=reached, final_stage=dict(stage),
                failed_gates=dict(gates), events=dict(events),
                worst=dict(coverage_min=worst("coverage", min), ground_min=worst("ground", min), slip_mm_max=worst("slip_mm", max),
                           path_mm_max=worst("path_mm", max), tip_mm_min=worst("tip_mm", min), wrist_Nm_max=worst("wrist_Nm", max),
                           duty_ratio_max=worst("duty_ratio", max), wheel_slip_mm_max=worst("wheel_slip_mm", max),
                           slip_ratio_max=worst("slip_ratio", max), time_s_max=worst("time_s", max), time_s_min=worst("time_s", min),
                           guide_slide_mm_max=worst("guide_slide_mm", max), head_N_peak_max=worst("head_N_peak", max),
                           skid_contact_min=worst("skid_contact", min), seam_carry_max=worst("seam_carry", max)),
                strict_slip_10mm=dict(complete_and_within_10mm=sum(1 for r in sel if r["complete"] and r.get("strict_slip_10mm")),
                                      note="complete cycles whose firm-hand travel along the tube also stayed within the inherited 10 mm"),
                wall_s_total=round(sum(r.get("wall_s", 0.) for r in sel), 0),
                rest_mm_max=max((r["final"]["rest_mm"] for r in ran if "final" in r), default=None),
                failures=[dict(seed=r["seed"], stage=r["stage"], events=r.get("events"), failed_gates=[k for k, ok in r.get("gates", {}).items() if not ok],
                               refusal=r.get("refusal"), tool_contacts=r.get("tool_contacts")) for r in sel if not r["complete"]])
    out = dict(batch=batch, evaluation="simulation only; M accurate scene state, E delayed lossy control with dead-reckoned base; no A, no P",
               machine="outboard155 integrated household robot (robot.home_layout.machine options)", fixtures=0,
               rest_state="tool leans against a plain wall, floppy neck (no free-standing stop)",
               gates=dict(GATES), near_floor_m=NEAR,
               source_sha256=config.get("source_sha256"),
               floor_core_sha256=core_hash(path / "src" / "fable" / "floor") if (path / "src" / "fable" / "floor").is_dir() else None,
               args=config.get("args"), ranges=config.get("ranges"),
               seeds=config.get("seeds"), cells=cells)
    target = ROOT / "fable" / "evidence" / f"{batch}.json"
    target.write_text(json.dumps(out, indent=1) + "\n")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--batch")
    ap.add_argument("--summarize", default="")
    ap.add_argument("--tools", default="stick,swiffer")
    ap.add_argument("--modes", default="M,E")
    ap.add_argument("--n", type=int, default=30)
    ap.add_argument("--seed0", type=int, default=53000)
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--nominal", action="store_true", help="the nominal request instead of drawn ones")
    ap.add_argument("--extra", default="{}", help="JSON overrides applied to every request")
    a = ap.parse_args()
    if a.summarize:
        out = summarize(a.summarize)
        print(json.dumps({k: {x: v[x] for x in ("requests", "complete", "wilson95", "refused", "final_stage", "failed_gates")}
                          for k, v in out["cells"].items()}, indent=1))
        return
    if a.workers > 3:
        raise SystemExit("at most 3 workers on the shared machine")
    out_dir = ROOT / ".local" / "fable" / "runs" / a.batch
    out_dir.mkdir(parents=True, exist_ok=True)
    if not os.environ.get("FABLE_SOURCE"):
        src, code = freeze(out_dir)
        env = dict(os.environ, FABLE_ROOT=str(ROOT), FABLE_SOURCE=code)
        sys.exit(subprocess.call([sys.executable, "-c", BOOT, str(src), *sys.argv[1:]], env=env, cwd=ROOT))
    from . import model
    extra = json.loads(a.extra)
    tools, modes = a.tools.split(","), a.modes.split(",")
    path = out_dir / "runs.jsonl"
    done = set()
    if path.exists():
        done = {json.loads(line)["run"] for line in path.read_text().splitlines()}
    jobs, seeds = [], {}
    for ti, tool in enumerate(tools):
        offset = 100 * (("stick", "swiffer").index(tool) + 1)
        seeds[tool] = [a.seed0 + offset + i for i in range(a.n)]
        for seed in seeds[tool]:
            q = model.request(tool=tool, seed=seed) if a.nominal else draw(tool, seed)
            for mode in modes:
                job = (dict(q, mode=mode), a.batch, extra)
                if f"{a.batch}-{tool}-{seed}-{mode}" not in done:
                    jobs.append(job)
    (out_dir / "config.json").write_text(json.dumps(dict(batch=a.batch, args=vars(a), ranges=None if a.nominal else RANGES,
                                                          seeds=seeds, source_sha256=os.environ["FABLE_SOURCE"]), indent=1))
    t0 = time.time()
    n = good = 0
    with mp.get_context("spawn").Pool(a.workers, maxtasksperchild=2) as pool, path.open("a") as stream:
        for r in pool.imap_unordered(attempt, jobs):
            stream.write(json.dumps(r) + "\n")
            stream.flush()
            n += 1
            good += r["complete"]
            print(f"{n}/{len(jobs)} {r['run']} stage={r['stage']} complete={r['complete']} events={r.get('events')} "
                  f"{time.time() - t0:.0f} s", flush=True)
    print(f"done {n} records, {good} complete, {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
