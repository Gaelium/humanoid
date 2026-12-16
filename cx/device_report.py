"""Recalculate the short-horizon equivalence and archived GPU replay checks.

The numerical report needs original local measurements. It performs no new
physics, loading only numeric arrays and whitelisting exportable fields.
"""
import csv
from hashlib import sha256
import json
from pathlib import Path
from statistics import median

import numpy as np

from . import rigid
from .reference import ROOT

LOCAL = ROOT/".local"
REPLAYS = {"flexhost": "8ddc0bba", "flexorder": "9ebd910b", "flexgpu128": "8b0a7bc5"}
LOGS = {"probe": "58ff4865", "ordered_aborted": "3b5c1d22", "ordered": "e2466b99",
        "parallel": "b9e37715", "depth": "634afc68", "rigid": "08d3984f", "ray": "a9c58245"}


def check(valid, msg):
    if not valid:
        raise ValueError(msg)


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def telemetry(name, code, *, before_allocation=False):
    tag = name.split("_")[0]
    aborted = name.endswith("_aborted")
    path, = (LOCAL/"cxjobs/device").glob(f"{tag}-{code}*.csv")
    with path.open() as fp:
        rows = list(csv.DictReader(fp))
    records = []
    for log in (LOCAL/"cx01/jobs").glob(f"gpu-{tag}-*.log"):
        lines = log.read_text().splitlines()
        if not any(path.name in s for s in lines):
            continue
        records.extend(json.loads(s.removeprefix("Device measurements "))
                       for s in lines if s.startswith("Device measurements "))
    summary, = records
    check(rows and len(rows) == summary["samples"], "Missing sensor rows")
    for col, field, op in (("temp", "peak_gpu_C", max), ("worker", "peak_worker_MiB", max),
                           ("free", "min_free_MiB", min), ("cpu", "peak_cpu_C", max),
                           ("util", "peak_activity_pct", max), ("power", "peak_W", max)):
        vals = [float(r[col]) for r in rows]
        check(np.isfinite(vals).all() and op(vals) == summary[field], "Wrong monitor extremum")
    samples = sum(float(r["worker"]) > 0 for r in rows)
    check(samples == summary["observed_worker_samples"] and
          ((before_allocation and aborted and not samples and summary["exit"] == -9)
           or (not before_allocation and samples > 0)), "Missing process attribution")
    check(all(int(r["locked"]) == int(r["foreign"]) == 0 for r in rows), "Competing worker")
    gaps = np.diff([0.] + [float(r["s"]) for r in rows])
    check(min(gaps) > 0 and abs(max(gaps)-summary["max_interval_ms"]*.001) < .00011,
          "Gap accounting")
    check((rows[-1]["state"] == "abort") == aborted, "Guard result changed")
    return dict(summary, samples_sha256=digest(path))


def audit_cloth(batch, replay, host):
    original = json.loads((ROOT/"evidence/runs"/(batch+".0000.jsonl")).read_bytes().splitlines()[0])
    path = LOCAL/"replays/runs"/("replay-"+replay+".0000.jsonl")
    row = json.loads(path.read_bytes())
    check(row["parent"] == original["id"], "Wrong replay parent")
    check(all(row[k] == original[k] for k in ("initial", "config_sha256", "assets_sha256",
                                              "revision", "code_sha256", "outcome", "events")),
          "Original replay identity or decision changed")
    m = row["metrics"]
    prior = original["metrics"]
    changed = [k for k in prior if prior[k] != m.get(k)]
    x, y = [np.asarray(r["endpoint_mm"]) for r in (m, prior)]
    check(m["steps"] == 200 and m["worlds"] == (128 if batch == "flexgpu128" else 1)
          and x.shape == y.shape == (35, 3), "Wrong replay dimensions")
    if host is None:
        host = x
    record = dict(source=row["parent"], replay=row["id"], sha256=digest(path),
                  revision=row["revision"], decision=row["outcome"], events=row["events"],
                  metric_differences=changed, performance=row["performance"], wall_s=row["wall_s"],
                  metrics={k:m[k] for k in ("steps", "worlds", "spread_mm", "displacement_mm")},
                  prior_spread_mm=prior["spread_mm"],
                  max_vs_prior_mm=float(abs(x-y).max()),
                  max_vs_host_norm_mm=float(np.linalg.norm(x-host, axis=1).max()))
    return record, host


def variation(measures):
    """Report each offending index and worst error under small solver jitter."""
    return dict(failures=[m["failures"] for m in measures],
                counts=[m["within"] for m in measures],
                phases=[m["per_phase"] for m in measures],
                peaks={k:max(m["peaks"][k] for m in measures) for k in rigid.LIMITS})


def rigid_checks(folder=rigid.OUT):
    poses, results, identity = {}, {}, None
    for mode in ("native", "host", "warp"):
        path = folder/(mode+".json")
        r = json.loads(path.read_bytes())
        data = folder/r["data"]
        check(data.resolve().parent == folder and data.suffix == ".npz" and
              digest(data) == r["sha256"], "Raw arrays changed")
        if identity is None:
            identity = r["identity"]
        check(r["batch"] == rigid.BATCH and mode == r["mode"] and r["identity"] == identity
              and set(r["reference"]) == set(poses), "Missing comparison or mismatched inputs")
        with np.load(data, allow_pickle=False) as a:
            f = a["features"]
            check(f.shape == (rigid.REPS, rigid.N, 25) and np.isfinite(f).all(), "Invalid features")
            identical = {k:all(x.tobytes() == a[k][0].tobytes() for x in a[k][1:])
                         for k in a.files}
        references = {}
        for control, p in poses.items():
            expected = [rigid.compare(p[0], x) for x in f]
            check(expected == r["reference"][control], "Pair audit failed")
            references[control] = variation(expected)
        check([rigid.compare(f[0], x) for x in f[1:]] == r["repeats"], "Repeat audit failed")
        poses[mode] = f
        times = r["times"]
        check(len(times) == rigid.REPS and all(0 < t["integrate_s"] and t["elapsed_s"] > 0
                                               and t["cpu_s"] > 0 for t in times), "Invalid timing")
        medians = {k:median([t[k] for t in times]) for k in ("elapsed_s", "integrate_s", "cpu_s")}
        check(r["rate"] == rigid.N*rigid.STEPS/medians["elapsed_s"], "Rate audit failed")
        results[mode] = dict(source_sha256=digest(path), source=r["revision"], solver=r["solver"],
                             array_sha256=r["sha256"], setup_s=r["setup_s"], times=times,
                             medians=medians, rate=r["rate"], references=references, bit_repeats=identical,
                             repeats=variation(r["repeats"]))
    check(identity["harness"] == digest(Path(rigid.__file__)) and
          identity["xml"] == digest(folder/"fixture.xml"), "Fixture or harness changed")
    passed = [set(range(rigid.N)) - {i for indices in v["failures"] for i in indices}
              for v in results["warp"]["references"].values()]
    return dict(inputs=identity, results=results, limits=rigid.LIMITS,
                both_cpus=len(set.intersection(*passed)),
                rate_ratio=results["warp"]["rate"]/results["host"]["rate"])


def report():
    host, cloth = None, {}
    for name, ident in REPLAYS.items():
        cloth[name], host = audit_cloth(name, ident, host)
    return dict(batch="cxdevice01", rigid=rigid_checks(), towel=cloth,
                supervision={name:telemetry(name, code) for name,code in LOGS.items()})


if __name__ == "__main__":
    print(json.dumps(report(), indent=2, sort_keys=True, allow_nan=False))
