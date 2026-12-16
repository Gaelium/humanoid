"""Independent numerical replay of cxik01. No device or task execution."""
import json
import math

import numpy as np

from . import ik_panel as panel, ik_bench as bench
from .device_report import telemetry, check, digest
from .reference import sha


def review(block, saved, fresh):
    records = block["records"]
    required = [(i, m) for i in range(bench.REPS)
                for m in (bench.METHODS if i % 2 == 0 else bench.METHODS[::-1])]
    check([(r["repeat"], r["method"]) for r in records] == required, "Different trial order")
    for r in records:
        check(all(math.isfinite(r[k]) and r[k] > 0. for k in ("wall_s", "cpu_s")), "Invalid times")
        ms = r["kernel_ms"]
        check(ms is None if r["method"] == "vector" else math.isfinite(ms) and ms > 0., "Wrong event")
    summary = bench.summary(records)
    check(all(block[k] == v for k, v in summary.items()), "Inconsistent summary")
    for key, value in {"line_queries": fresh["minimum"].size, "stations": fresh["margin"].size,
                       "feasible": int(np.sum(fresh["minimum"] >= 0))}.items():
        check(value == block[key], "Altered panel or counts")
    original = saved["vector"]
    check(bench.compare(original, fresh)["passed"], "Changed host computation")
    for method in bench.METHODS:
        output = saved[method]
        diff = bench.compare(original, output)
        check(diff["passed"], "Incorrect numerical result")
        key = sha(b"".join(output[k].tobytes() for k in sorted(output)))
        for row in (r for r in records if r["method"] == method):
            check(row["digest"] == key and row["comparison"] == diff, "Changed output or error bound")
    return {**summary, **{k:block[k] for k in ("line_queries", "stations", "feasible", "setup_s")},
            "checks":{name:bench.compare(original, saved[name]) for name in ("dense", "compact")}}


def report():
    arrays, identity = panel.read()
    filename = panel.OUT/"result.json"
    raw = json.loads(filename.read_bytes())
    path = panel.OUT/raw["data"]
    check(raw["panel"] == identity and raw["revision"] == identity["revision"] and
          raw["batch"] == panel.BATCH and panel.activate() == identity["frozen"], "Different experiment")
    check(path.resolve().parent == panel.OUT and path.suffix == ".npz"
          and digest(path) == raw["sha256"], "Different results")
    from fable import kin
    with np.load(path, allow_pickle=False) as data:
        tables = {method:{k[len(method)+1:]:data[k] for k in data.files if k.startswith(method+"_")}
                  for method in bench.METHODS}
        check(len(data.files) == 7 and list(tables["compact"]) == ["minimum"], "Wrong columns")
    full = review(raw["aggregate"], tables, bench.vector(kin, arrays)[0])
    parts = []
    start = count = 0
    check(len(raw["rooms"]) == len(identity["rooms"]), "Wrong rooms")
    for i, (seed, group) in enumerate(bench.split(arrays, identity["rooms"])):
        block = raw["rooms"][i]
        check(block["seed"] == seed, "Changed seed")
        end = start + len(group["stations"])
        total = count + len(group["counts"])
        subset = {m:{k:v[:, count:total] if k == "minimum" else v[:, start:end]
                     for k, v in u.items()} for m, u in tables.items()}
        parts.append(dict(seed=seed, task=identity["rooms"][i]["task"],
                          **review(block, subset, bench.vector(kin, group)[0])))
        start, count = end, total
    device = telemetry("ik", "2f473c05")
    check(device["exit"] == 0, "Unsuccessful device audit")
    return dict(batch=panel.BATCH, revision=raw["revision"], fable=identity["fable"],
                samples=identity["sha256"], outputs=raw["sha256"], timings=digest(filename),
                telemetry=device, aborted=telemetry("ik_aborted", "8f04582c", before_allocation=True),
                hardware=raw["aggregate"]["hardware"], aggregate=full, requests=parts)


if __name__ == "__main__":
    print(json.dumps(report(), sort_keys=True, indent=2, allow_nan=False))
