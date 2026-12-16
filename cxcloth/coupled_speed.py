"""cxcloth10. Matched CPU and CUDA timing of the full resolution G3 hand operator.

The three-layer geometry stays fixed. Each measurement includes one packet
transfer per 60-step exchange and returns both average wrenches. The last
vertex force and tangential state are collected separately from timed work.
"""
import argparse
import csv
import json
import math
import os
import resource
from time import perf_counter, process_time
from types import SimpleNamespace
from uuid import uuid4

import numpy as np

from robot import ledger, shell_resume
from .access import CHECKPOINT, HERE, digest
from .coupled_setup import BASE, ROOT, ACTIVATE, SUBSTEPS, build, device_hand, serial, stack_identity
from .coupled_log import link, now, write_json
from .coupled_study import require_guard
from .reaction import journal

BATCH = "cxcloth10"
OUT = BASE.parent/BATCH
CELLS = ("nodes2", "stagger2", "nodes8", "stagger8")
TICKS = (41120, 41280, 45245)
REPS = 5
COUNT = len(CELLS)*len(TICKS)*2
RTOL = .0005
FORCE, MOMENT, MEMORY = 5.e-6, 5.e-7, 1.e-7


def fixtures():
    """Use exactly the archived settled stack and the authenticated measured poses."""
    path = HERE/"results"/"cxcloth07.csv"
    with path.open() as f:
        lookup = {(int(r["case"]), r["rule"], int(r["tick"]), r["pad"]): float(r["result_N"])
                  for r in csv.DictReader(f)}
    inputs, records = [], []
    for name in CELLS:
        a = build(name)
        case = int(a.cell.end == 8)
        meta, raw, hashes = journal(ROOT/".local/progress", a.row)
        directory = BASE.parent/f"cxcloth05_{case}"
        data = directory/"positions.npz"
        evidence = (directory/f"cxcloth05_{case}.json").read_bytes()
        replay = json.loads(evidence)
        if (not replay["replay"]["passed"] or replay["id"] != a.row["id"]
                or replay["checkpoint"] != CHECKPOINT or replay["status"] != "complete"
                or replay["journal"] != hashes or replay["replay"]["state_sha256"] != meta["rigid"]
                or replay["shard_sha256"] != a.record["shard_sha256"]
                or replay["local_sha256"] != digest(data.read_bytes())):
            raise ValueError("Changed reaction or pose archive")
        with np.load(data, allow_pickle=False) as source:
            if (not np.array_equal(source["origin"], a.origin)
                    or not np.array_equal(source["ticks"], ACTIVATE+np.arange(meta["steps"]))):
                raise ValueError("Unexpected coordinate system or clock")
            live = source["packet"][np.asarray(TICKS)-ACTIVATE]
        packets = np.concatenate((live, live), axis=0)
        packets[:len(TICKS), :, 4:] = 0.
        x = raw["w_before"]-a.origin
        if (x.shape != a.x.shape or packets.shape != (6, 2, 6, 3)
                or not np.isfinite(x).all() or not np.isfinite(packets).all()
                or not np.any(live[:, :, 4:])):
            raise ValueError("Invalid benchmark geometry")
        reference = [[lookup[case, a.cell.rule, t, k] for k in ("inboard", "outboard")] for t in TICKS]
        records.append(dict(cell=name, mesh=a.g.hash(), sites=a.record["sites_sha256"],
                            count=a.record["sites"], replay=digest(evidence),
                            fixture=shell_resume.signature(dict(x=x, packets=packets)),
                            stationary_N=reference))
        inputs.append((a, x, packets))
    info = dict(source=stack_identity(), cells=records, static_csv=digest(path.read_bytes()),
                benchmark=digest((HERE/"coupled_speed.py").read_bytes()),
                protocol=digest((HERE/"protocol10.md").read_bytes()),
                ticks=list(TICKS), repeats=REPS, substeps=SUBSTEPS)
    return inputs, info


def make_exchange(wp, a, x, packets, cuda):
    """Identical geometry, force reset, shape checks, histories and reductions."""
    g = a.g
    material = np.vstack([np.tile([r, rho, 2-j], (n, 1))
                          for j, (n, r, rho) in enumerate(a.stack.strata)])
    n = len(g.vertices)
    s = SimpleNamespace(dt=a.config["dt"], fixed=True, sheet=g,
                        x=wp.array(x, dtype=wp.vec3d), v=wp.zeros(n, dtype=wp.vec3),
                        faces=wp.array(g.triangles, dtype=wp.vec3i),
                        force=wp.zeros(n, dtype=wp.vec3l), high=wp.zeros(10, dtype=float),
                        material=wp.array(material, dtype=wp.vec3))
    hand = device_hand(a, s)

    def chain():
        hand.memory.zero_()
        hand.high.zero_()
        s.high.zero_()
        for i in range(SUBSTEPS):
            s.force.zero_()
            hand.before(s, i)

    # Execute one warm substep on each backend before CUDA graph capture.
    hand.pose.assign(packets[0])
    hand.before(s, 0)
    wp.synchronize_device()
    if cuda:
        with wp.ScopedCapture() as graph:
            chain()

    def one(packet):
        hand.pose.assign(packet)
        if cuda:
            wp.capture_launch(graph.graph)
        else:
            chain()
        return hand.output.numpy()/SUBSTEPS

    def inspect():
        flags = np.r_[s.high.numpy(), hand.high.numpy()[[0, 3]]]
        if not np.isfinite(flags).all() or flags.any():
            raise ValueError("Invalid contact diagnostic or reduction")
        return s.force.numpy().copy(), hand.memory.numpy().copy()

    return packets, one, inspect


def measure(plans, meter, capture=False):
    elapsed = perf_counter()
    cpu = process_time()
    replies, finals, memories = [], [], {}
    guard_s = 0.
    for j, (packets, one, inspect) in enumerate(plans):
        memory = []
        for packet in packets:
            if meter and len(replies) % 4 == 0:
                before = perf_counter()
                meter.check()
                guard_s += perf_counter()-before
            replies.append(one(packet))
            if capture:
                force, shear = inspect()
                finals.append(force)
                memory.append(shear)
        if capture:
            memories["memory"+str(j)] = np.stack(memory)
    out = np.stack(replies)
    stats = dict(wall_s=perf_counter()-elapsed, cpu_s=process_time()-cpu, meter_check_s=guard_s)
    if out.shape != (COUNT, 2, 3, 3) or not np.isfinite(out).all():
        raise ValueError("Missing paired wrenches")
    result = dict(replies=out)
    if capture:
        result.update(force=np.stack(finals), **memories)
    return result, stats


def compare_replies(a, b):
    """Absolute plus relative component limits. Compare both pad wrenches and layers."""
    if a.shape != b.shape or a.shape != (COUNT, 2, 3, 3) or not np.isfinite(a+b).all():
        raise ValueError("Invalid comparison")
    atol = np.array([FORCE, MOMENT, FORCE])[None, None, :, None]
    err = np.abs(a-b)
    passed = np.all(err <= atol+RTOL*np.abs(b), axis=(1, 2, 3))
    return dict(within=int(passed.sum()), failed=np.flatnonzero(~passed).tolist(),
                force_N=float(err[:, :, 0].max()), moment_Nm=float(err[:, :, 1].max()),
                normal_N=float(err[:, :, 2].max()), exact=bool(np.array_equal(a, b)))


def validate(data, records):
    out = data["replies"].reshape(len(CELLS), -1, 2, 3, 3)
    fixed = out[:, :len(TICKS), :, 2, 0]
    expected = np.array([r["stationary_N"] for r in records])
    err = np.abs(fixed-expected)
    gate = err <= FORCE+RTOL*np.abs(expected)
    clear = bool(not out[:, :, 1].any() and not out[:, :, :, 2, 1:].any())
    if expected.shape != fixed.shape or not np.isfinite(expected).all():
        raise ValueError("Changed static targets")
    return dict(stationary_N=fixed.tolist(), peak_error_N=float(err.max()),
                static_passes=int(gate.sum()), detached_clean=clear, valid=bool(gate.all() and clear))


def cross(a, b):
    replies = compare_replies(a["replies"], b["replies"])
    if a["force"].shape != b["force"].shape or a["force"].shape != (COUNT, 10644, 3):
        raise ValueError("Final vertex shape changed")
    f = float(np.max(np.abs(a["force"].astype(float)-b["force"])))/2**32
    delta = []
    for j in range(len(CELLS)):
        x, y = a["memory"+str(j)], b["memory"+str(j)]
        count = 41883 if CELLS[j].startswith("nodes") else 48153
        if x.shape != (6, count, 2, 3) or x.shape != y.shape or not np.isfinite(x+y).all():
            raise ValueError("Friction state changed")
        delta.append(float(np.abs(x-y).max()))
    return dict(replies=replies, vertex_N=f, memory_m=max(delta),
                valid=not replies["failed"] and f <= FORCE and max(delta) <= MEMORY)


def timing_report(stats, startup):
    samples = np.asarray([s["wall_s"] for s in stats])
    if len(samples) != 1+REPS or not np.isfinite(samples).all() or not np.all(samples > 0.):
        raise ValueError("Invalid timing")
    median = float(np.median(samples[1:]))
    return dict(setup_s=startup, first_batch_s=float(samples[0]),
                inclusive_first_s=startup+float(samples[0]), warm_median_s=median,
                warm_min_s=float(samples[1:].min()), warm_max_s=float(samples[1:].max()),
                warm_cpu_s=float(np.median([s["cpu_s"] for s in stats[1:]])),
                exchanges_per_s=COUNT/median, hand_steps_per_s=COUNT*SUBSTEPS/median)


def acceleration(gpu, cpu):
    delta = cpu["warm_median_s"]-gpu["warm_median_s"]
    overhead = gpu["inclusive_first_s"]-cpu["inclusive_first_s"]
    crossover = 1 if overhead <= 0. else (1+math.ceil(overhead/delta) if delta > 0. else None)
    return dict(first_ratio=cpu["inclusive_first_s"]/gpu["inclusive_first_s"],
                warm_ratio=cpu["warm_median_s"]/gpu["warm_median_s"],
                first_faster_or_equal_batch=crossover)


def original(identity):
    base = json.loads((OUT/"cpu.json").read_bytes())
    name = OUT/base["file"]
    if (name.parent != OUT or name.resolve() != name or base["identity"] != identity
            or base["mode"] != "cpu" or digest(name.read_bytes()) != base["data_sha256"]):
        raise ValueError("Require a matching authenticated CPU run")
    with np.load(name, allow_pickle=False) as source:
        raw = {k: source[k] for k in source.files}
    return base, raw


def run(mode):
    if mode == "cuda":
        require_guard()
        if not (OUT/"cpu.json").is_file():
            raise ValueError("Run the guarded CPU control first")
    elif mode != "cpu" or os.environ.get("CUDA_VISIBLE_DEVICES") != "" or len(os.sched_getaffinity(0)) != 1:
        raise RuntimeError("Use the single-core CPU guard")
    if OUT.resolve() != OUT:
        raise ValueError("Unexpected redirected folder")
    OUT.mkdir(parents=True, exist_ok=True)
    target = OUT/(mode+".json")
    if target.exists():
        raise ValueError("Completed backend exists")
    attempt = mode+"-"+uuid4().hex
    start = dict(utc=now(), invocation=attempt, mode=mode, batch=BATCH, revision=ledger.revision())
    write_json(OUT/(attempt+".start.json"), start)
    t0 = perf_counter()
    inputs, identity = fixtures()
    prep = perf_counter()-t0
    if mode == "cpu":
        local = BASE.parent/"warp-cpu"
        if local.resolve() != local:
            raise ValueError("Redirected CPU cache")
        local.mkdir(exist_ok=True)
        os.environ["WARP_CACHE_PATH"] = str(local)
    import warp as wp
    wp.config.quiet = True
    from robot.weave import device, timing
    history = []
    perf = {}
    with device(dict(device="cuda:0" if mode == "cuda" else "cpu"), 512) as meter:
        plans = []
        for args in inputs:
            if meter:
                meter.check()
            plans.append(make_exchange(wp, *args, mode == "cuda"))
        wp.synchronize_device()
        with timing(meter, perf):
            setup = perf_counter()-t0
            for _ in range(1+REPS):
                history.append(measure(plans, meter))
        evidence, _ = measure(plans, meter, capture=True)
        if meter:
            meter.check()
    clocks = [s for _, s in history]
    repeats = [compare_replies(row["replies"], evidence["replies"]) for row, _ in history]
    check = validate(evidence, identity["cells"])
    valid = check["valid"] and all(r["exact"] for r in repeats)
    time_report = timing_report(clocks, setup)
    report = dict(**start, identity=identity, common_preparation_s=prep, measurements=clocks,
                  timing=time_report, repeats=repeats, controls=check, performance=perf)
    if mode == "cuda":
        cpu, raw = original(identity)
        agreement = cross(evidence, raw)
        speed = acceleration(time_report, cpu["timing"])
        valid = valid and cpu["valid"] and agreement["valid"]
        report.update(agreement=agreement, speed=speed,
                      warm_qualified=valid and speed["warm_ratio"] >= 1.20)
    data = OUT/(attempt+".npz")
    link(data, lambda f: np.savez_compressed(f, **evidence, timed=np.stack([v["replies"] for v, _ in history])))
    report.update(valid=valid, file=data.name, data_sha256=digest(data.read_bytes()),
                  peak_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                  finished=now(), elapsed_s=perf_counter()-t0)
    write_json(target, serial(report))
    print(json.dumps(serial(report), allow_nan=False), flush=True)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("mode", choices=("cpu", "cuda"))
    run(cli.parse_args().mode)
