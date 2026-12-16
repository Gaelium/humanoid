"""cxdepth01. Compare synchronized Warp/CUDA and CPU depth operations on identical bytes."""
import argparse
import csv
import json
import os
import sys
import time

import numpy as np

from robot import home_view

from . import fixture_store, fresh, optics, policy, refresh, study
from .stats import elapsed, wilson

BATCH = "cxdepth01"
OUT = study.SCRATCH/BATCH
FILES = ("depthbench.py", "depthkernels.py", "depth_protocol.md",
         "refresh.py", "fresh.py", "fixture_store.py", "refresh_protocol.md")
OPS = ("clean", "direct")
ENGINES = ("cpu", "gpu")
EPS = 1.e-8


def guarded_device():
    """Never import a CUDA library while exporting or checking CPU controls."""
    if os.environ.get("CX_GPU_GUARDED") != "1":
        raise RuntimeError("Use cx.device to launch the depth benchmark")
    from . import depthkernels
    return depthkernels.Device(home_view.calibration("right"))


def classify(counts, peak):
    """A four-integer and one-double readback. No scene, scenario or score."""
    before, pairs, holes, window = counts
    if (not 0 <= pairs <= before or not 0 <= holes <= min(49, before-pairs)
            or not 0 <= window <= min(pairs, 25) or not np.isfinite(peak) or not 0 <= peak <= 20.+EPS):
        raise ValueError("Out-of-range reduction")
    quality = dict(before=before, pairs=pairs, most_lost=holes)
    if pairs < 1200:
        reason = "few_pairs"
    elif 5*pairs < 4*before:
        reason = "coverage"
    elif holes >= 31:
        reason = "local_gap"
    elif window < 15:
        reason = "no_patch"
    else:
        return dict(quality, result="changed" if peak > 8. else "pass",
                    reason="depth" if peak > 8. else "", peak=peak)
    return dict(quality, result="unknown", reason=reason)


def clean_record(reference, actual, origin):
    if reference.dtype != np.uint16 or actual.dtype != reference.dtype or actual.shape != reference.shape:
        raise ValueError("Changed depth format")
    ref = study.digest(reference.astype("<u2").tobytes())
    got = study.digest(actual.astype("<u2").tobytes())
    return dict(cpu=ref, gpu=got, different=int(np.count_nonzero(reference != actual)),
                unknown_filled=int(np.count_nonzero((origin == 0) & (actual != 0))),
                missing=int(np.count_nonzero(origin == 0)), kept=int(np.count_nonzero(actual)))


def direct_record(reference, actual):
    keys = ("before", "pairs", "most_lost", "reason", "result")
    error = abs(reference.get("peak", 0.)-actual.get("peak", 0.))
    exact = all(reference[k] == actual[k] for k in keys)
    return dict(cpu=reference, gpu=actual, error=error,
                same=bool(exact and ("peak" in reference) == ("peak" in actual) and error <= EPS))


def accepted(operation, record):
    if operation == "direct":
        return record["same"]
    if operation == "clean":
        return record["different"] == 0 and record["unknown_filled"] == 0 and record["cpu"] == record["gpu"]
    raise ValueError("Unknown camera operation")


def measure(engine, first, second):
    def call(f, *args):
        start = time.perf_counter_ns()
        value = f(*args)
        return value, time.perf_counter_ns()-start
    if engine is None:
        clean, clean_ns = call(policy.clean, second.image)
        direct, direct_ns = call(fresh.direct, first, second)
    else:
        clean, clean_ns = call(engine.clean, second.image)
        direct, direct_ns = call(lambda: classify(*engine.compare(first, second)))
    return clean, direct, dict(clean=clean_ns, direct=direct_ns)


def pair(engine, first, second, gpu_first):
    if gpu_first:
        b, d, gpu = measure(engine, first, second)
        a, c, cpu = measure(None, first, second)
    else:
        a, c, cpu = measure(None, first, second)
        b, d, gpu = measure(engine, first, second)
    return dict(clean=clean_record(a, b, second.image), direct=direct_record(c, d),
                cpu=cpu, gpu=gpu, gpu_first=gpu_first, last=second.digest)


def synthetic():
    cam = home_view.calibration("right")
    image = np.full((cam.height, cam.width), 1100, np.uint16)
    # Islands near edges distinguish clipping from wraparound.
    image[:2, :2] = [[1300, 1308], [1307, 1320]]
    image[-1, -1] = 1300
    first = optics.Frame(cam, image)
    for level in (1100, 1050, 1150, 0, 3001):
        changed = image.copy()
        changed[180:191, 248:259] = level
        yield first, optics.Frame(cam, changed)
    yield first, optics.Frame(cam, np.zeros_like(image))


def warm(device):
    for i, (first, second) in enumerate(synthetic()):
        sample = pair(device, first, second, bool(i % 2))
        if any(not accepted(op, sample[op]) for op in OPS):
            raise ValueError(f"Failed controlled optical check {i}: {sample}")


def comparable(identity):
    """CPU and GPU environments must agree on sources, settings and public cases."""
    return {k: v for k, v in identity.items() if k not in ("packages", "python", "threads")}


def origin():
    manifest = json.loads((refresh.OUT/"manifest.json").read_text())
    raw = (refresh.OUT/"rows.jsonl").read_bytes()
    rows = list(map(json.loads, raw.splitlines()))
    jobs = refresh.jobs()
    if (comparable(manifest["identity"]) != comparable(refresh.metadata()) or
            [r["id"] for r in rows] != list(jobs)):
        raise ValueError("Incomplete or different cxrefresh01 source")
    checkpoint = study.checkpoint()
    for row, (case,) in zip(rows, jobs.values(), strict=True):
        refresh.verify(row, case, checkpoint)
    info = dict(batch=refresh.BATCH, commit=manifest["commit"], raw_digest=study.digest(raw),
                packages=manifest["identity"]["packages"], python=manifest["identity"]["python"],
                source=manifest["identity"]["files_sha256"])
    return info, rows


def metadata(control, gpu):
    spec = dict(source=control, gpu=gpu, tolerance=EPS, exposures=list(refresh.EXPOSURES), operations=list(OPS))
    return study.identity(BATCH, spec, [study.ROOT/"cxsense"/k for k in FILES])


def reference_check(sample, record):
    expected = {k: v for k, v in record["D"].items() if k not in ("cpu_s", "wall_s")}
    cpu = sample["direct"]["cpu"]
    return bool(sample["last"] == record["frame"] and direct_record(expected, cpu)["same"])


class Run:
    def __init__(self):
        start = time.perf_counter()
        self.device = guarded_device()
        warm(self.device)
        self.setup_s = round(time.perf_counter()-start, 6)

    def __call__(self, i, row):
        first, frames = fixture_store.load(refresh.OUT/"frames", row, refresh.EXPOSURES)
        results = {}
        for j, name in enumerate(refresh.EXPOSURES):
            sample = pair(self.device, first, frames[name], bool((i+j) % 2))
            sample["reference"] = reference_check(sample, row["scenarios"][name])
            results[name] = sample
        # A second CUDA pass of the ordinary repeat pair is a determinism check only.
        again, decision, _ = measure(self.device, first, frames["repeat"])
        initial = results["repeat"]
        reproducible = bool(study.digest(again.astype("<u2").tobytes()) == initial["clean"]["gpu"]
                            and decision == initial["direct"]["gpu"])
        out = dict(task=row["task"], cell=row["cell"], image=first.digest, archive=row["archive"]["sha256"],
                   setup_s=self.setup_s, stable=reproducible, exposures=results)
        self.setup_s = 0.
        return out


def verify(row, source, i):
    if ((row["task"], row["cell"], row["image"], row["archive"]) !=
            (source["task"], source["cell"], source["image"], source["archive"]["sha256"])
            or set(row["exposures"]) != set(refresh.EXPOSURES)):
        raise ValueError("Unmatched case or exposure")
    for j, name in enumerate(refresh.EXPOSURES):
        s = row["exposures"][name]
        old = source["scenarios"][name]
        if (s["last"] != old["frame"] or reference_check(s, old) != s["reference"]
                or s["gpu_first"] != bool((i+j) % 2)
                or any(s[engine][op] <= 0 for op in OPS for engine in ENGINES)
                or s["direct"] != direct_record(s["direct"]["cpu"], s["direct"]["gpu"])):
            raise ValueError("Modified exposure or inconsistent report")


def read(control, source):
    meta = json.loads((OUT/"manifest.json").read_text())
    raw = (OUT/"rows.jsonl").read_bytes()
    rows = list(map(json.loads, raw.splitlines()))
    expected = metadata(control, meta["identity"]["spec"]["gpu"])
    if (comparable(expected) != comparable(meta["identity"])
            or [r["id"] for r in rows] != [s["id"] for s in source]):
        raise ValueError("Incomplete or different cxdepth01 source")
    for i, (row, old) in enumerate(zip(rows, source, strict=True)):
        verify(row, old, i)
    return meta, study.digest(raw), rows


def latency(rows, op):
    values = np.asarray([[[[r["exposures"][name][eng][op] for eng in ENGINES]
                          for name in refresh.EXPOSURES] for r in rows if r["task"] == task]
                         for task in refresh.TASKS], float)*1.e-6
    t = values.reshape(-1, len(ENGINES))
    c, g = t.T
    medians = np.median(values, axis=(1, 2))
    delta = medians[:, 0]-medians[:, 1]
    rng = np.random.default_rng(393)
    boot = delta[rng.integers(len(delta), size=(10_000, len(delta)))].mean(axis=1)
    return dict(cpu_ms=elapsed(c), cuda_ms=elapsed(g), ratio=float(np.median(c)/np.median(g)),
                cuda_faster=int(np.count_nonzero(g < c)), task_median_saving_ms=float(delta.mean()),
                task_mix95_ms=np.quantile(boot, [.025, .975]).tolist(),
                latency_gate=bool(np.median(c) >= 1.5*np.median(g) and np.quantile(g, .95) <= 5.))


def report(meta, digest, rows):
    cases = [s for r in rows for s in r["exposures"].values()]
    size = len(cases)
    controls = sum(s["reference"] for s in cases)
    stable = sum(r["stable"] for r in rows)
    methods = {}
    for op in OPS:
        success = sum(accepted(op, s[op]) for s in cases)
        times = latency(rows, op)
        methods[op] = dict(equal=success, equal_wilson95=wilson(success, size), **times,
                           retain=bool(success == controls == size and stable == len(rows) and times["latency_gate"]))
    info = {k: v for k, v in meta["identity"].items() if k != "files"}
    info.update(commit=meta["commit"], start=meta["start"], rows_sha256=digest,
                cuda_setup_s=sum(r["setup_s"] for r in rows),
                measured_wall_s=round(sum(r["elapsed_s"] for r in rows), 4),
                measured_cpu_s=round(sum(r["cpu_s"] for r in rows), 4), max_rss_kib=max(r["max_rss_kib"] for r in rows),
                pairs=size, cases=len(rows), repeat_stable=stable, original_cpu_matches=controls,
                second_pixels=size*512*384, missing=sum(s["clean"]["missing"] for s in cases),
                retained=sum(s["clean"]["kept"] for s in cases),
                different=sum(s["clean"]["different"] for s in cases),
                invalid_filled=sum(s["clean"]["unknown_filled"] for s in cases),
                max_score_error=max(s["direct"]["error"] for s in cases), operations=methods)
    return info


def export(rows, stream):
    w = csv.writer(stream, lineterminator="\n")
    w.writerow(("task", "cell", "exposure", "gpu_first", "stable", "reference", "missing", "kept", "different",
                "invalid_filled", "cpu_result", "gpu_result", "direct_equal", "error", "cpu_clean_us",
                "gpu_clean_us", "cpu_direct_us", "gpu_direct_us", "first_sha16", "last_sha16", "cuda_clean_sha16"))
    for r in rows:
        for name in refresh.EXPOSURES:
            s = r["exposures"][name]
            c, d = s["clean"], s["direct"]
            w.writerow((r["task"], r["cell"], name, int(s["gpu_first"]), int(r["stable"]), int(s["reference"]),
                        c["missing"], c["kept"], c["different"], c["unknown_filled"],
                        d["cpu"]["result"], d["gpu"]["result"], int(d["same"]), d["error"],
                        *(round(s[eng][op]*.001, 3) for op in OPS for eng in ENGINES),
                        r["image"][:16], s["last"][:16], c["gpu"][:16]))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("command", choices=("smoke", "run", "resume", "report", "csv"))
    command = cli.parse_args().command
    if command == "smoke":
        engine = Run()
        print("CUDA depth checks", engine.device.info, engine.setup_s, file=sys.stderr, flush=True)
        return
    control, source = origin()
    if command in ("run", "resume"):
        engine = Run()
        jobs = {r["id"]: (idx, r) for idx, r in enumerate(source)}
        study.checked_log(metadata(control, engine.device.info), command == "resume", jobs, engine)
        return
    meta, digest, rows = read(control, source)
    if command == "csv":
        export(rows, sys.stdout)
    else:
        print(json.dumps(report(meta, digest, rows), sort_keys=True, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
