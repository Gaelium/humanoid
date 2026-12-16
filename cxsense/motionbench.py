"""cxmotion01. Shadow optical veto on the immutable 20 Hz plate approach and reach."""
import argparse
import csv
import json
import os
import sys
import time
from unittest.mock import patch

import mujoco as mj
import numpy as np

from . import depthbench, fresh, motion_frames as source, raycross, raygeometry, raysmoke, selfview, study
from .stats import elapsed

BATCH = "cxmotion01"
DIRECTORY = study.SCRATCH/BATCH
FILES = (*raycross.FILES, "cxray02.json", "cxplate01.json", "cxplate01.csv",
         "selfview.py", "motion_frames.py", "motionbench.py", "motion_protocol.md")


def metadata(info, jobs, apparatus):
    spec = dict(source=info, jobs={k: list(v) for k, v in jobs.items()}, apparatus=apparatus,
                conditions=list(source.CONDITIONS), vetoes=list(selfview.METHODS), age_ms=selfview.FRAME_MS,
                radius_px=selfview.RADIUS)
    return study.identity(BATCH, spec, [study.ROOT/"cxsense"/p for p in FILES])


class Events:
    """Time individual CUDA kernels without changing frozen launch inputs or reductions."""
    def __init__(self):
        if os.environ.get("CX_GPU_GUARDED") != "1":
            raise RuntimeError("Use cx.device")
        import warp as wp
        from . import depthkernels, raykernels
        self.wp, self.original = wp, wp.launch
        self.rays = raykernels.cast_kernel
        self.direct = (depthkernels.compare_pixels, depthkernels.horizontal, depthkernels.vertical)
        self.events = [(wp.Event(enable_timing=True), wp.Event(enable_timing=True)) for _ in range(5)]
        self.log = []

    def launch(self, kernel, *args, **kwargs):
        if kernel is not self.rays and not any(kernel is k for k in self.direct):
            return self.original(kernel, *args, **kwargs)
        start, end = self.events[len(self.log)]
        self.log.append(kernel)
        self.wp.record_event(start)
        result = self.original(kernel, *args, **kwargs)
        self.wp.record_event(end)
        return result

    def measure(self, engine, projector, view, method):
        self.log.clear()
        with patch.object(self.wp, "launch", self.launch):
            start = time.perf_counter_ns()
            ready = selfview.prepare(view, method, projector)
            split = time.perf_counter_ns()
            decision = selfview.decide(engine, ready)
            end = time.perf_counter_ns()
        expected = [] if ready[0] is None else ([] if method == "D" else [self.rays]*2)+list(self.direct)
        if len(self.log) != len(expected) or any(a is not b for a, b in zip(self.log, expected)):
            raise RuntimeError("Unexpected kernel count or order")
        times = [float(self.wp.get_event_elapsed_time(*pair)) for pair in self.events[:len(self.log)]]
        if any(t < 0 or not np.isfinite(t) for t in times):
            raise ValueError("Invalid event time")
        stats = dict(wall_ns=end-start, prepare_ns=split-start, direct_ns=end-split,
                     mask_events_ms=sum(times[:-3]), direct_events_ms=sum(times[-3:]))
        return decision, stats, ready


class CPUModel:
    @staticmethod
    def cast(m, v, eye, rays):
        return raycross.raybench.cpu_cast(m, v, eye, rays)


class Run:
    def __init__(self, streams, fixture):
        start = time.perf_counter()
        renderer = raygeometry.device()
        raysmoke.check(renderer)
        self.engine = depthbench.guarded_device()
        depthbench.warm(self.engine)
        self.scene = source.Scene(renderer, streams, fixture)
        self.projector = selfview.Projector(renderer)
        self.host = selfview.Projector(CPUModel())
        if self.host.xml != self.projector.xml:
            raise ValueError("Different self-projection models")
        self.clock = Events()
        self.identity = dict(device=renderer.info, robot=study.digest(self.projector.xml.encode()),
                             can=self.scene.variant)
        self.setup_s = time.perf_counter()-start

    def check(self, view, method, ready, gpu):
        """Control for both self-projection and D on the same frames."""
        cpu, reason = selfview.prepare(view, method, self.host)
        if cpu is None or ready[0] is None:
            return bool(cpu is ready[0] and reason == ready[1] == gpu["reason"] and gpu["result"] == "unknown")
        if any(a.digest != b.digest for a, b in zip(cpu, ready[0], strict=True)):
            return False
        return depthbench.direct_record(fresh.direct(*cpu), gpu)["same"]

    def __call__(self, phase, index, sentinel):
        simulated = self.scene.acquire(index, sentinel)
        results = {}
        for j, condition in enumerate(source.CONDITIONS):
            view = simulated.input(condition)
            choices = {}
            offset = (index+j) % len(selfview.METHODS)
            for method in selfview.METHODS[offset:]+selfview.METHODS[:offset]:
                decision, stats, prepared = self.clock.measure(self.engine, self.projector, view, method)
                control = self.check(view, method, prepared, decision) if sentinel else None
                digests = [frame.digest for frame in prepared[0]] if prepared[0] else []
                choices[method] = dict(decision, **stats, prepared=digests, verified=control)
            results[condition] = choices
        # No policy sees these scoring fields.
        result = dict(index=index, phase=phase, sentinel=sentinel, decisions=results,
                      setup_s=self.setup_s, survey=simulated.audit())
        self.setup_s = 0.
        return result


def validate(r, job):
    if (r["phase"], r["index"], r["sentinel"]) != job or set(r["decisions"]) != set(source.CONDITIONS):
        raise ValueError("Unmatched recorded frame or missing scenario")
    frames = r["survey"]["frames"]
    if (set(frames) != {*source.CONDITIONS, "prior"}
            or set(r["survey"]["checks"]) != (set(source.SCENES) if job[2] else set())
            or frames["outage"] != study.digest(bytes(512*384*2))):
        raise ValueError("Unexpected optical fixture")
    for condition, decisions in r["decisions"].items():
        if set(decisions) != set(selfview.METHODS):
            raise ValueError("Unmatched methods")
        for method, answer in decisions.items():
            if (answer["result"] not in ("changed", "unknown", "pass")
                    or (answer["verified"] is not None) != job[2]
                    or answer["wall_ns"] != answer["prepare_ns"]+answer["direct_ns"]
                    or answer["wall_ns"] <= 0 or answer["direct_events_ms"] < 0 or answer["mask_events_ms"] < 0
                    or (method == "D" and answer["prepared"] != [frames["prior"], frames[condition]])):
                raise ValueError("Timing, control or input mismatch")


def compatible(rows):
    outcomes = [r for r in rows if r["sentinel"]]
    ray = [z for r in outcomes for z in r["survey"]["checks"].values()]
    answers = [z for r in outcomes for d in r["decisions"].values() for z in d.values()]
    return dict(casts=len(ray), all_rays=bool(ray) and all(z["equal"] and raycross.matches(z) for z in ray),
                verified=sum(z["verified"] for z in answers), checks=len(answers),
                all_checks=bool(answers) and all(z["verified"] for z in answers))


def credit(row, method):
    s, d = row["survey"], row["decisions"]
    return (s["penetration_mm"] <= 1.e-6 and s["visible"]
            and selfview.attributed(d["moving"][method], d["can"][method]))


def counts(rows, method):
    n = len(rows)
    def decisions(condition):
        outcomes = [r["decisions"][condition][method]["result"] for r in rows]
        return {s: outcomes.count(s) for s in ("pass", "changed", "unknown")}
    overlap = sum(r["survey"]["penetration_mm"] > 1.e-6 for r in rows)
    uncompromised = [r for r in rows if r["survey"]["penetration_mm"] <= 1.e-6]
    visible = sum(r["survey"]["visible"] for r in uncompromised)
    detected = sum(credit(r, method) for r in rows)
    gains = sum(credit(r, method) and not credit(r, "D") for r in rows)
    losses = sum(not credit(r, method) and credit(r, "D") for r in rows)
    false = n-decisions("moving")["pass"]
    quiet = n-decisions("frozen")["pass"]
    unknown = decisions("outage")["unknown"]
    return dict(n=n, intersecting=overlap, eligible=visible, hidden=len(uncompromised)-visible,
                attributed=detected, gains=gains, losses=losses, late_unflagged=n-false,
                pauses=false, frozen_pauses=quiet, outage_unknown=unknown,
                counts={k: decisions(k) for k in source.CONDITIONS},
                pass_gate=bool(n == source.N and visible >= 8 and detected*10 >= 9*visible
                               and false <= 2 and quiet <= 1 and unknown == n))


def timings(rows, method):
    x = [d[method] for r in rows for d in r["decisions"].values()]
    return {tag: elapsed([d[k]*scale for d in x]) for tag, k, scale in (
        ("wall_ms", "wall_ns", 1.e-6), ("preprocessing_ms", "prepare_ns", 1.e-6),
        ("D_ms", "direct_ns", 1.e-6), ("mask_events_ms", "mask_events_ms", 1.),
        ("direct_events_ms", "direct_events_ms", 1.))}


def summarize(rows):
    control = compatible(rows)
    out = dict(verification=control, n=len(rows), phases={}, times={}, retain={})
    for phase in source.PHASES:
        part = [r for r in rows if r["phase"] == phase]
        scores = {m: counts(part, m) for m in selfview.METHODS}
        metrics = {k: elapsed([r["survey"][k] for r in part])
                   for k in ("translation_mm", "rotation_deg", "nearer")}
        out["phases"][phase] = dict(metrics=metrics, scores=scores)
    for m in selfview.METHODS:
        out["times"][m] = timings(rows, m)
        if m == "D":
            continue
        group = [r["scores"][m] for r in out["phases"].values()]
        all_wall = [x[m]["wall_ns"] for r in rows for x in r["decisions"].values()]
        out["retain"][m] = bool(control["all_rays"] and control["all_checks"]
                                and all(x["pass_gate"] for x in group)
                                and sum(x["gains"]-x["losses"] for x in group) >= 4
                                and np.quantile(all_wall, .95) <= 40_000_000)
    return out


def export(rows):
    writer = csv.writer(sys.stdout, lineterminator="\n")
    extra = ("translation_mm", "rotation_deg", "measured_mm", "measured_deg", "penetration_mm",
             "labelled", "observed", "nearer", "largest_patch", "visible")
    fields = ("result", "reason", "before", "pairs", "most_lost", "peak", "wall_ns", "prepare_ns",
              "direct_ns", "mask_events_ms", "direct_events_ms", "verified")
    writer.writerow(("phase", "index", "scenario", "method", *extra, "attributed", *fields,
                     "first_sha16", "last_sha16"))
    for r in rows:
        survey = r["survey"]
        for scenario in source.CONDITIONS:
            for method in selfview.METHODS:
                record = r["decisions"][scenario][method]
                writer.writerow((r["phase"], r["index"], scenario, method, *(survey[k] for k in extra),
                                 credit(r, method) if scenario == "can" else "", *(record.get(k) for k in fields),
                                 survey["frames"]["prior"][:16], survey["frames"][scenario][:16]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("run", "resume", "report", "csv"))
    args = parser.parse_args()
    info, streams, fixture = source.load()
    jobs = source.indices(streams["phase"])
    if args.command in ("run", "resume"):
        if mj.__version__ != "4.1.0" or os.environ.get("CX_GPU_GUARDED") != "1":
            raise RuntimeError("Use the authorized camera CUDA environment")
        run = Run(streams, fixture)
        study.checked_log(metadata(info, jobs, run.identity), args.command == "resume", jobs, run)
        return
    meta = json.loads((DIRECTORY/"manifest.json").read_text())
    raw = (DIRECTORY/"rows.jsonl").read_bytes()
    rows = list(map(json.loads, raw.splitlines()))
    identity = meta["identity"]
    expected = metadata(info, jobs, identity["spec"]["apparatus"])
    if depthbench.comparable(identity) != depthbench.comparable(expected) or [r["id"] for r in rows] != list(jobs):
        raise ValueError("Incomplete or changed source")
    for row in rows:
        validate(row, jobs[row["id"]])
    if args.command == "csv":
        export(rows)
        return
    data = {k: v for k, v in identity.items() if k != "files"}
    data["spec"].pop("jobs")
    data.update(commit=meta["commit"], start=meta["start"], rows_sha256=study.digest(raw),
                cpu_s=round(sum(r["cpu_s"] for r in rows), 4), wall_s=round(sum(r["elapsed_s"] for r in rows), 4),
                setup_s=round(sum(r["setup_s"] for r in rows), 4), peak_kib=max(r["max_rss_kib"] for r in rows),
                cuda_scene_cast_ms=elapsed([v*1.e-6 for r in rows for v in r["survey"]["cast_ns"].values()]),
                results=summarize(rows))
    print(json.dumps(data, sort_keys=True, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
