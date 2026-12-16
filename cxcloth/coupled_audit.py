"""Read-only CPU audit of completed cxcloth09 original-site Grip records.

Re-read the historical journal authenticated by cxcloth05. Independently
check the simulation clocks, saved states, observer and acquisition. No
force updates or simulation. This cannot certify a supervisor clean exit.
"""
import argparse
import json
import math
import os
import time
from uuid import uuid4

import numpy as np

from robot import ledger, shell_resume
from .access import HERE, digest
from .coupled_frames import scene
from .coupled_log import now, write_json
from .coupled_setup import BASE, ROOT, serial
from .reaction import journal

OUT = BASE.parent/"audit"
FIRST, LAST, START, CLOSE = 37519, 47200, 38200, 40800
CONTROL = ("nodes2", "nodes8")


def require(test, field):
    if not test:
        raise ValueError(f"Failed Grip audit · {field}")


def match(observed, expected, field):
    require(math.isclose(observed, expected, rel_tol=1.e-12, abs_tol=1.e-12), field)


def check_observation(row, tick, reaction):
    """Compare each 200 Hz packet with its two 4 kHz normal channels."""
    require(row["tick"] == tick and row["lower_N"] == reaction[:, 2, 1].max(), "sample clock or lower load")
    for key in ("edge_x_mm", "body_x_mm", "edge_up_mm", "front_up_mm"):
        require(math.isfinite(row[key]), key)
    for k, name in enumerate(("inboard", "outboard")):
        point = row[name]
        n = reaction[k, 2, 0]
        f = point["sampled_N"]
        require(point["exchange_N"] == n and math.isfinite(f) and f >= 0., "top load")
        valid = min(n, f) > .001 and abs(n-f) <= max(.0005, .2*n)
        require(point["matched"] == valid, "contact eligibility")
        speed = point["relative_mm_s"]
        travel = point["along_mm_s"]
        if valid:
            require(math.isfinite(speed) and abs(travel) <= speed+1.e-10, "tangential velocity")
        else:
            require(speed is None and travel is None, "unresolved travel")


def check_motion(rows, probe):
    require(len(rows) == probe["samples"] == 450, "observer count")
    require(probe["lower_peak_N"] == max(r["lower_N"] for r in rows), "sampled lower peak")
    require(probe["front_peak_up_mm"] == max(r["front_up_mm"] for r in rows), "front lift")
    for region in ("edge", "body"):
        rec = probe[region]
        for direction, sign in (("inward", 1.), ("outward", -1.)):
            moves = [r[region+"_x_mm"]*sign for r in rows]
            sustained = any(min(moves[i:i+5]) >= 4. for i in range(len(moves)-4))
            require(rec[direction+"_mm"] == max(moves) and rec[direction+"_20ms"] == sustained,
                    region+" excursion")
    for name in ("inboard", "outboard"):
        rec = probe[name]
        points = [r[name] for r in rows]
        used = [p for p in points if p["matched"]]
        pairs = [(a, b) for a, b in zip(points, points[1:]) if a["matched"] and b["matched"]]
        require(rec["observations"] == len(used) and rec["paired_ms"] == 5*len(pairs), "path duration")
        for field, label in (("relative_mm_s", "loaded_path_mm"), ("along_mm_s", "closing_path_mm")):
            match(rec[label], math.fsum(a[field]+b[field] for a, b in pairs)/400., label)
        total = math.fsum(p["exchange_N"] for p in points)
        if total:
            match(rec["coverage"], math.fsum(p["exchange_N"] for p in used)/total, "matched impulse")
        else:
            require(rec["coverage"] is None, "unloaded pad coverage")
        require(rec["resolved"] == bool(len(pairs) >= 4 and total and rec["coverage"] >= .90),
                "motion eligibility")


def check_closure(history, acquisition, score):
    grip = history[CLOSE-FIRST:LAST-FIRST, :, 2]
    normal = grip[:, :, 0]
    pairs = np.minimum(normal[:, 0], normal[:, 1])
    require(len(grip) == score["closure_ticks"] == 6400, "closure duration")
    np.testing.assert_array_equal(acquisition, pairs[-480::20])
    require(len(acquisition) == 24 and score["lower_peak_N"] == grip[:, :, 1].max(), "acquisition shape")
    require(score["bilateral_50mN"] == np.count_nonzero(pairs >= .05), "bilateral count")
    require(score["acquisition_50mN"] == np.count_nonzero(pairs[-480:] >= .05), "closing count")
    hit = sum(v >= .05 for v in acquisition)
    require(score["bite"] == hit/24 and score["carry_eligible"] == (hit >= 22), "acquisition decision")
    pre = score["preimpact"]
    require(pre["ticks"] == 4978, "comparison clock")
    for n, rec in ((4978, pre), (6400, score)):
        for j, vals in enumerate(normal[:n].T):
            require(rec["peak_N"][j] == max(vals) and rec["ticks_above_mN"][j] == np.count_nonzero(vals > .001),
                    "top normal summary")
            match(rec["normal_mNs"][j], math.fsum(vals)/4., "normal impulse")
            if n == 4978:
                require(pre["dropouts"][j] == np.count_nonzero(vals <= 1.e-12), "complete dropouts")
    return hit


def read_json(path):
    require(path.resolve() == path, "redirected data file")
    return json.loads(path.read_bytes())


def audit(name):
    if name not in CONTROL:
        raise ValueError("Check an unmodified hand and controller")
    data = scene(name, "grip")
    report, folder, a = data.record, data.folder, data.a
    start = read_json(folder/(report["run"]+".start.json"))
    registration = read_json(folder/"registration.json")
    require(start["through"] == "grip" and report["outcome"] == "diagnostic"
            and all(report[k] == v for k, v in start.items()), "invocation identity")
    require(registration["revision"] == report["revision"]
            and all(report[k] == v for k, v in registration["registration"].items()), "registration")
    control = HERE/"results"/f"cxcloth05_{CONTROL.index(name)}.json"
    frozen = read_json(control)
    _, original, identity = journal(ROOT/".local/progress", a.row)
    require(frozen["id"] == a.row["id"] and frozen["replay"]["passed"]
            and identity == report["journal"] == frozen["journal"]
            and frozen["shard_sha256"] == report["cell"]["shard_sha256"], "historical input")
    require(report["interference_tick"] == round(4000*frozen["replay"]["first_pad_s"])
            and report["monitor_events"].get("collision") == frozen["replay"]["collision_s"], "collision event")
    expected = original["journal"][:LAST-FIRST+1]
    ledger_sha = digest(expected.tobytes())
    progress = report["progress"]
    require(len(expected) == progress["fresh"]+progress["restored"] == 9682
            and report["clock"] == 580920 and progress["begin"] == FIRST and progress["end"] == LAST+1
            and progress["blocks"] == 49 and progress["reactions_sha256"] == ledger_sha, "ledger")
    require(report["performance"]["new_steps"] == 60*progress["fresh"]
            and report["performance"]["replayed_exchanges"] == progress["restored"], "resumption clock")
    require(report["archive_control_ok"] and report["archive"] == dict(ticks=9682, exact=True,
            first_changed=None, max_wrench_delta=0., max_normal_delta_N=0.), "reported archive comparison")

    rows, frames, snapshots = [], 0, 0
    link = report["root_sha256"]
    begin = FIRST
    observer_start = None
    for number, end in enumerate(range(37600, LAST+1, 200)):
        path = folder/f"block-{number:04d}.npz"
        require(path.resolve() == path, "block redirection")
        raw, sha = shell_resume.unpack(path)
        meta = json.loads(str(raw["meta"]))
        require((meta["previous"], meta["begin"], meta["end"]) == (link, begin, end+1), "block linkage")
        require(raw["clock"].tolist() == [(end+1-FIRST)*60], "shell substep clock")
        require(meta["observed"] == (end-37520)//20+1, "coverage observations")
        require(raw["journal"].shape == (end+1-begin, 2, 3, 3) and raw["journal"].dtype == np.float64
                and raw["journal"].tobytes() == expected[begin-FIRST:end+1-FIRST].tobytes(), "archive bytes")
        require(np.isfinite(raw["x"]).all() and np.isfinite(raw["v"]).all(), "finite shell state")
        np.testing.assert_array_equal(raw["w_x"], raw["x"]+a.origin)
        np.testing.assert_array_equal(raw["w_last"], raw["w_x"])
        np.testing.assert_array_equal(raw["w_forces"].T, expected[end-FIRST, :, 2, :2])
        if end >= START:
            if observer_start is None:
                observer_start = raw["probe_start"]
                require(observer_start.shape == a.sheets[-1].vertices.shape
                        and np.isfinite(observer_start).all(), "observer reference")
            np.testing.assert_array_equal(raw["probe_start"], observer_start)
        samples = list(range(max(START, (begin+19)//20*20), min(end+1, LAST), 20))
        require(len(samples) == len(meta["observations"]), "block observer count")
        for tick, row in zip(samples, meta["observations"], strict=True):
            check_observation(row, tick, expected[tick-FIRST])
            rows.append(row)
        first = 0 if number == 0 else (begin+159)//160*160
        display = list(range(first, end+1, 160))
        active = [i for i in display if i >= FIRST]
        require(raw["views"].shape == (len(display), a.m.ngeom, 12)
                and raw["statistics"].shape == (len(display), 6)
                and raw["articles"].shape == (len(active), len(a.x), 3), "film dimensions")
        for idx, tick in enumerate(display):
            require(tick == frames*160, "film clock")
            forces = expected[tick-FIRST, :, 2] if tick >= FIRST else np.zeros((2, 3))
            np.testing.assert_array_equal(raw["statistics"][idx, [2, 4]], [forces[:, 0].min(), forces[:, 1].max()])
            frames += 1
        if end % 160 == 0:
            np.testing.assert_array_equal(raw["articles"][-1], raw["w_x"].astype("<f4"))
            snapshots += 1
        link, begin = sha, end+1

    require(begin == LAST+1 and link == progress["chain_sha256"] and frames == 296
            and snapshots == 13 and meta["rigid_sha256"] == report["terminal_rigid_sha256"], "terminal state")
    require(all(progress[k] == meta[k] for k in ("margin_mm", "margin_tick", "observed")), "coverage fields")
    for body in ("lift", "drag"):
        match(report["lower_"+body+"_mm"], 1000.*meta["task"]["other_"+body], "lower motion")
    check_motion(rows, report["probe"])
    hit = check_closure(expected, meta["task"]["acquisition"], report["grip"])
    return dict(cell=name, run=report["run"], report_sha256=data.report_sha256,
                cxcloth05_sha256=ledger.hash_file(control), historical_journal=identity,
                first_tick=FIRST, last_tick=LAST, exchanges=len(expected), shell_steps=report["clock"],
                blocks=49, sha256=link, reactions_sha256=ledger_sha, observer_rows=len(rows),
                observed=meta["observed"], frames=frames, coincident_snapshots=snapshots,
                acquisition_samples=24, acquired=hit, verified_prefix=True, supervisor_exit_checked=False)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("cell", choices=CONTROL)
    args = cli.parse_args()
    if os.environ.get("CUDA_VISIBLE_DEVICES") != "" or len(os.sched_getaffinity(0)) != 1:
        cli.error("Use cx.cool on one CPU lane")
    require(OUT.resolve() == OUT, "redirected audit path")
    folder = OUT/f"{args.cell}-{uuid4().hex}"
    folder.mkdir(exist_ok=False, parents=True)
    header = dict(revision=ledger.revision(), utc=now(), code_sha256=ledger.hash_file(HERE/"coupled_audit.py"))
    write_json(folder/"started.json", header)
    start, cpu = time.perf_counter(), time.process_time()
    result = audit(args.cell)
    summary = dict(**header, **result, elapsed_s=time.perf_counter()-start, cpu_s=time.process_time()-cpu)
    write_json(folder/"summary.json", summary)
    print(folder.name, json.dumps(serial(summary), allow_nan=False), flush=True)


if __name__ == "__main__":
    main()
