"""Recheck each measured wait-policy result against the common CUDA source."""
import json
from statistics import median

import numpy as np

from . import rigid, waitbench as study
from .cuda_wait import require_context, target
from .device_report import telemetry
from .reference import ROOT, sha


def measurements(row, baseline):
    source = study.OUT/row["arrays"]
    if source.resolve().parent != study.OUT or sha(source.read_bytes()) != row["features_sha256"]:
        raise ValueError("Changed local data")
    with np.load(source, allow_pickle=False) as data:
        actual = data["features"]
    if actual.shape != (study.REPS, *baseline.shape):
        raise ValueError("Missing predictions")
    tests = [rigid.compare(baseline, x) for x in actual]
    policy = row["policy"]
    wanted = target(policy["initial"], 0, policy["policy"])
    require_context(wanted, policy["actual"], policy["active"])
    if (row["equivalent"] != all(r["all_within"] for r in tests) or
            row["within"] != [r["within"] for r in tests] or
            row["maxima"] != {k:max(r["peaks"][k] for r in tests) for k in rigid.LIMITS}):
        raise ValueError("Invalid comparison")
    return dict(row, medians={k:median(t[k] for t in row["times"])
                              for k in ("cpu_s", "elapsed_s", "integrate_s")})


def report():
    results = study.prior(len(study.STAGES))
    record = json.loads((rigid.OUT/"warp.json").read_bytes())
    raw = rigid.OUT/record["data"]
    if raw.resolve().parent != rigid.OUT or any(r["reference_sha256"] != sha(raw.read_bytes())
                                               for r in results):
        raise ValueError("Different CUDA baseline")
    with np.load(raw, allow_pickle=False) as original:
        rows = [measurements(r, original["features"][0]) for r in results]
    for row in rows:
        # Pair each process with the unique monitor covering its measurement interval.
        name = "wait-"+row["stage"]
        matches = []
        for f in (ROOT/".local/cxjobs/device").glob(name+"-*.csv"):
            lines = f.read_text().splitlines()[1:]
            if lines and lines[0].split(",")[0] < row["begin"] < row["end"] < lines[-1].split(",")[0]:
                matches.append(f.stem.split("-")[-1])
        code, = matches
        row["supervisor"] = telemetry(name, code)
        if row["supervisor"]["exit"] != 0:
            raise ValueError("Unsuccessful worker")
        del row["arrays"]
    return dict(batch=study.BATCH, summary=study.score(rows), processes=rows)


if __name__ == "__main__":
    print(json.dumps(report(), indent=2, sort_keys=True, allow_nan=False))
