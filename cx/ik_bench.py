"""cxik01. Alternate vectorized CPU and CUDA screening, with CPU-visible results."""
import argparse
import json
import os
from statistics import median
from time import perf_counter, process_time
from uuid import uuid4

import numpy as np

from . import ik_panel as panel
from .reference import git, sha
from .worker import store, now

REPS = 8
METHODS = ("vector", "dense", "compact")
TOL = 1.e-9


def vector(kin, arrays):
    # One contiguous vector call per arm and branch for the whole panel.
    table, counts = arrays["stations"], arrays["counts"]
    indices = np.cumsum(counts)-counts
    joints, margin, minimum = [], [], []
    for group, (_, branch) in enumerate(panel.GROUPS):
        g = arrays["geometry"][group//2]
        arm = kin.Arm(int(g[0]), *g[1:5], g[5:11], g[11:17])
        q, r = kin.inverse(arm, table[:, :6], (table[:, 6], 0., 0.), branch)
        joints.append(q)
        margin.append(r)
        minimum.append(np.minimum.reduceat(r, indices))
    return dict(joints=np.stack(joints), margin=np.stack(margin), minimum=np.stack(minimum)), None


def compare(reference, result):
    if set(result) not in (set(reference), {"minimum"}):
        raise ValueError("Unexpected IK outputs")
    errors, changes = {}, {}
    for name, b in result.items():
        a = reference[name]
        if (a.shape != b.shape or a.dtype != b.dtype or not np.isfinite(a).all() or
                not np.isfinite(b).all() or a.dtype != np.float64):
            raise ValueError("Incorrect result dimensions or nonfinite IK")
        errors[name] = float(np.max(abs(a-b)))
        if name != "joints":
            changes[name] = dict(gains=int(np.sum((a < 0) & (b >= 0))),
                                 losses=int(np.sum((a >= 0) & (b < 0))))
    return dict(maxima=errors, changes=changes, passed=max(errors.values()) <= TOL and
                all(not any(r.values()) for r in changes.values()))


def smoke():
    # Disjoint asymmetric arms. No scored inputs and no physics integration.
    from .ik_warp import Screen
    from fable import kin
    rng = np.random.default_rng(57)
    arrays = dict(stations=rng.uniform([.28,-.49,.36,-3.,-.8,-4.,-.1],
                                       [.96,.51,1.33,3.,1.65,4.,.12], (900, 7)),
                  counts=np.full(100, 9, dtype=np.int32),
                  geometry=np.array([[s,.358+.01*s,.24,.04,.114, .17,-2.8,-2.9,-3.,-1.,-2.99,
                                      1.27,2.8,2.9,3.,1.6,2.99] for s in (1,-1)]))
    ref, _ = vector(kin, arrays)
    engine = Screen(arrays)
    for dense in (True, False):
        data, ms = engine.run(arrays, dense)
        diff = compare(ref, data)
        print("Synthetic screening", dense, diff, ms, flush=True)
        if not diff["passed"] or not ms > 0:
            raise RuntimeError("Synthetic IK check failed")


def summary(records):
    aggregate = {}
    for mode in METHODS:
        rows = [r for r in records if r["method"] == mode]
        if len(rows) != REPS or any(r["wall_s"] <= 0 for r in rows):
            raise ValueError("Incomplete timings")
        times = [r["wall_s"] for r in rows]
        aggregate[mode] = dict(median_s=median(times), max_s=max(times),
                               cpu_s=median(r["cpu_s"] for r in rows),
                               matched=all(r["comparison"]["passed"] for r in rows),
                               bit_repeats=len({r["digest"] for r in rows}) == 1)
        if mode != "vector":
            ratio = aggregate["vector"]["median_s"]/median(times)
            aggregate[mode].update(speedup=ratio, median_kernel_ms=median(r["kernel_ms"] for r in rows))
    ok = all(t["matched"] and t["bit_repeats"] for t in aggregate.values())
    return dict(measurements=aggregate, offer_shadow=ok and aggregate["compact"]["speedup"] >= 1.5)


def split(arrays, rooms):
    j, k = 0, 0
    for row in rooms:
        j1, k1 = j+row["stations"], k+row["lines"]
        group = dict(stations=arrays["stations"][j:j1], counts=arrays["counts"][k:k1],
                     kind=arrays["kind"][k:k1], geometry=arrays["geometry"])
        if sum(group["counts"]) != row["stations"]:
            raise ValueError("Segment crosses request boundary")
        yield row["seed"], group
        j, k = j1, k1
    if j != len(arrays["stations"]) or k != len(arrays["counts"]):
        raise ValueError("Partial panel")


def matched(kin, arrays):
    from .ik_warp import Screen
    start = perf_counter()
    screen = Screen(arrays)

    def call(method):
        if method == "vector":
            return vector(kin, arrays)
        return screen.run(arrays, method == "dense")

    reference, _ = call("vector")
    for mode in METHODS[1:]:
        call(mode)
    setup = perf_counter()-start
    times = []
    saved = {}
    for i in range(REPS):
        order = METHODS if i % 2 == 0 else METHODS[::-1]
        for name in order:
            stamp = now()
            t, cpu = perf_counter(), process_time()
            value, ms = call(name)
            cost, usage = perf_counter()-t, process_time()-cpu
            if ms is not None and not ms > 0:
                raise ValueError("Invalid CUDA interval")
            diff = compare(reference, value)
            digest = sha(b"".join(value[k].tobytes() for k in sorted(value)))
            times.append(dict(repeat=i, method=name, started=stamp, wall_s=cost, cpu_s=usage,
                              comparison=diff, kernel_ms=ms, digest=digest))
            if i == 0:
                saved.update({name+"_"+key:arr for key,arr in value.items()})
    report = summary(times)
    block = dict(hardware=screen.info, setup_s=setup, records=times,
                 line_queries=int(reference["minimum"].size), stations=int(reference["margin"].size),
                 feasible=int(np.sum(reference["minimum"] >= 0)), **report)
    return block, saved


def benchmark(frozen):
    from fable import kin
    if (panel.OUT/"result.json").exists():
        raise ValueError("Completed study")
    arrays, identity = panel.read()
    if frozen != identity["frozen"]:
        raise ValueError("Different frozen controller")
    aggregate, saved = matched(kin, arrays)
    rooms = []
    for seed, group in split(arrays, identity["rooms"]):
        record, _ = matched(kin, group)
        rooms.append(dict(seed=seed, **record))
    for field in ("line_queries", "stations", "feasible"):
        if sum(r[field] for r in rooms) != aggregate[field]:
            raise ValueError("Different vector baseline")
    data = panel.OUT/("ik-"+uuid4().hex+".npz")
    with data.open("xb") as f:
        np.savez(f, **saved)
    result = dict(batch=panel.BATCH, revision=git("rev-parse","HEAD").decode().strip(),
                  panel=identity, start_semantics="after verified inputs",
                  data=data.name, sha256=sha(data.read_bytes()), aggregate=aggregate, rooms=rooms)
    store(panel.OUT/"result.json", result)
    print(aggregate["measurements"], sum(r["offer_shadow"] for r in rooms), "of", len(rooms))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("mode", choices=("smoke", "run"))
    option = cli.parse_args().mode
    if os.environ.get("CX_GPU_GUARDED") != "1":
        raise RuntimeError("Require cx.device")
    frozen = panel.activate()
    if option == "smoke":
        smoke()
    else:
        benchmark(frozen)


if __name__ == "__main__":
    main()
