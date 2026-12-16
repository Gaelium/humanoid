"""cxmotion02. Paired moving-camera foreground warnings with measured nuisance costs."""
import argparse
import csv
import json
import os
import sys
import time

import mujoco as mj
import numpy as np

from . import (depthbench, foreground, fresh, front_cases as source, front_smoke, motionbench,
               raycross, raygeometry, raysmoke, selfview, study)
from .stats import elapsed

BATCH = "cxmotion02"
OUT = study.SCRATCH/BATCH
FILES = (*motionbench.FILES, "cxmotion01.json", "foreground.py", "front_cuda.py", "front_smoke.py",
         "front_cases.py", "frontbench.py", "front_protocol.md")
METHODS = ("M", "Q")
PHASES = source.prior.PHASES


def metadata(info, jobs, apparatus):
    spec = dict(source=info, frames_sha256=study.digest(study.compact(jobs).encode()), apparatus=apparatus,
                methods=list(METHODS), profiles=list(source.PROFILES), offsets={k: list(v) for k, v in source.INSERTS.items()},
                depth_mm=foreground.DELTA_MM, tolerance_mm=foreground.SELF_MM, pixels=foreground.SELF_PX,
                votes=foreground.MINIMUM)
    return study.identity(BATCH, spec, [study.ROOT/"cxsense"/p for p in FILES])


class Run:
    def __init__(self, streams, fixture):
        start = time.perf_counter()
        renderer = raygeometry.device()
        raysmoke.check(renderer)
        self.engine = depthbench.guarded_device()
        depthbench.warm(self.engine)
        self.scene = source.Scene(renderer, streams, fixture)
        self.projector = foreground.Projector(renderer)
        self.host = foreground.Projector(motionbench.CPUModel())
        if self.host.xml != self.projector.xml:
            raise ValueError("Different self-projection models")
        self.front = front_smoke.guarded(self.projector.camera)
        smoke = front_smoke.check(self.front, self.projector.camera)
        self.clock = motionbench.Events()
        self.identity = dict(device=renderer.info, robot=study.digest(self.projector.xml.encode()),
                             models={k: v[3] for k, v in self.scene.models.items()}, smoke=smoke, bytes=self.front.bytes)
        self.setup_s = time.perf_counter()-start

    def verify_host(self, view, gpu, query):
        """Check projected robot depth against a CPU model at designated ordinary pairs."""
        observations, reason = selfview.prepare(view, "M", self.host)
        if not observations:
            return reason == gpu["reason"] and query is None
        host = fresh.direct(*observations)
        if not depthbench.direct_record(host, gpu)["same"]:
            return False
        if query is None:
            return host["result"] == "unknown"
        expected = foreground.prepare(view, self.host)
        return (np.array_equal(expected.previous_self, query.previous_self)
                and np.array_equal(expected.predicted_self, query.predicted_self))

    def __call__(self, profile, phase, index, anchor, sentinel):
        observations = self.scene.observe(profile, index, anchor, sentinel)
        decisions = {}
        for name in (source.FULL if anchor else ("moving",)):
            view = observations.input(name)
            start = time.perf_counter_ns()
            masked, timing, _ = self.clock.measure(self.engine, self.projector, view, "M")
            warning, query = foreground.check(view, masked, self.projector, self.front)
            cost = time.perf_counter_ns()-start
            event = None if query is None else self.front.ms
            host = projected = None
            if sentinel:
                if name == "moving":
                    projected = self.verify_host(view, masked, query)
                if query is None:
                    host = warning["result"] == masked["result"] == "unknown"
                else:
                    host = foreground.reference(view.a.camera, query) == (warning["votes"], warning["local"])
            decisions[name] = dict(M=masked, Q=warning, mask_ns=timing["wall_ns"], wall_ns=cost,
                                   gpu_ms=event, host=host, projected=projected)
        evidence = observations.audit()
        row = dict(phase=phase, index=index, profile=profile, anchor=anchor, sentinel=sentinel,
                   decisions=decisions, fixtures=evidence, controls=observations.controls, setup_s=self.setup_s,
                   cast_ns=observations.cast_ns, hashes={k: frame.digest for k, frame in observations.frames.items()})
        self.setup_s = 0.
        return row


def validate(row, key, job, old):
    profile, phase, i, anchor, sentinel = job
    if ((row["id"], row["profile"], row["phase"], row["index"], row["anchor"], row["sentinel"]) != (key, *job)
            or set(row["decisions"]) != (set(source.FULL) if anchor else {"moving"})
            or set(row["fixtures"]) != ({*source.INSERTS, "removed"} if anchor else set())
            or set(row["hashes"]) != ({"prior", *source.FULL} if anchor else {"prior", "moving"})
            or set(row["controls"]) != ({"prior", "moving", *source.INSERTS, "removed"} if sentinel else set())):
        raise ValueError("Incompatible observations or fixture classification")
    for name, trial in row["decisions"].items():
        m, q = trial["M"], trial["Q"]
        if (m["result"] not in ("changed", "pass", "unknown") or trial["wall_ns"] < trial["mask_ns"]
                or (trial["host"] is not None) != sentinel
                or (trial["projected"] is not None) != (sentinel and name == "moving")):
            raise ValueError("Missing timing or host control")
        if m["result"] == "unknown":
            if q != dict(result="unknown", reason=m["reason"]) or trial["gpu_ms"] is not None:
                raise ValueError("Unknown veto was reversed")
        elif (foreground.classify(q["votes"], q["local"])["result"] != q["result"] or
              not trial["gpu_ms"] > 0):
            raise ValueError("Inconsistent foreground count")
    for obj in row["fixtures"].values():
        distance = obj["clearance_mm"]
        if (not np.isfinite(distance) or obj["valid"] != (distance > 1.) or obj["near"] != (1. < distance <= 30.)
                or obj["visible"] != (obj["largest_patch"] >= 15)):
            raise ValueError("Inconsistent visibility or clearance")
    if profile == "nominal" and anchor:
        origin = old[i]
        correct = all(row["hashes"][k] == h for k, h in origin["survey"]["frames"].items())
        for name, prior in origin["decisions"].items():
            correct &= depthbench.direct_record(prior["M"], row["decisions"][name]["M"])["same"]
        return bool(correct)
    return None


def ordinary(rows, method, name="moving", continuous=False):
    if not rows or len({(r["phase"], r["profile"]) for r in rows}) != 1:
        raise ValueError("Keep each profile and phase separate")
    statuses = [r["decisions"][name][method]["result"] for r in rows]
    out = dict(n=len(statuses), alarms=statuses.count("changed"), unknown=statuses.count("unknown"),
               pauses=len(statuses)-statuses.count("pass"))
    if continuous:
        if any(b["index"] != a["index"]+1 for a, b in zip(rows, rows[1:])):
            raise ValueError("Discontinuous observations")
        run, peak, count = 0, 0, 0
        for status in statuses:
            if status == "pass":
                run = 0
            else:
                count += int(run == 0)
                run += 1
                peak = max(peak, run)
        out.update(bursts=count, longest=peak, nominal_ms=50*len(rows),
                   one_extra_ms=50*count, four_extra_ms=200*count)
    return out


def event(row, name, method):
    return row["decisions"][name][method]["result"]


def insertion(rows, names, near_only=False):
    all_pairs = [(row, key) for row in rows for key in names]
    valid = [(r, k) for r, k in all_pairs if r["fixtures"][k]["valid"]]
    selected = [(r, k) for r, k in valid if r["fixtures"][k]["near"] or not near_only]
    known = [(r, k) for r, k in selected if r["fixtures"][k]["visible"]]
    def changed(r, k, m):
        return event(r, k, m) == "changed"
    def cause(r, k, m):
        return event(r, "moving", m) == "pass" and changed(r, k, m)
    stats = dict(physical=len(selected), visible=len(known), gains=0, losses=0)
    if not near_only:
        stats["excluded"] = len(all_pairs)-len(valid)
    for m in METHODS:
        stats[m] = dict(changed=sum(changed(r, k, m) for r, k in selected),
                        unknown=sum(event(r, k, m) == "unknown" for r, k in selected),
                        passed=sum(event(r, k, m) == "pass" for r, k in selected),
                        attributed=sum(cause(r, k, m) for r, k in known))
    for r, k in known:
        m, q = cause(r, k, "M"), cause(r, k, "Q")
        stats["gains"] += int(q and not m)
        stats["losses"] += int(m and not q)
    stats["new_misses"] = sum(changed(r, k, "M") and event(r, k, "Q") == "pass" for r, k in selected)
    return stats


def evidence(rows, comparisons):
    flags = [flag for flag in comparisons if flag is not None]
    rays = [z for row in rows for z in row["controls"].values()]
    decisions = [d for r in rows for d in r["decisions"].values()]
    hosts = [d["host"] for d in decisions if d["host"] is not None]
    projected = [d["projected"] for d in decisions if d["projected"] is not None]
    matched = [z["equal"] and raycross.matches(z) for z in rays]
    checks = dict(archive=flags, same_scene=matched, same_projection=projected, host=hosts)
    valid = all(b and all(b) for b in checks.values())
    out = dict(verified={k: [sum(v), len(v)] for k, v in checks.items()}, phases={}, valid=valid)
    for profile in source.PROFILES:
        out["phases"][profile] = {}
        for phase in PHASES:
            group = [r for r in rows if r["phase"] == phase and r["profile"] == profile]
            tested = [r for r in group if r["anchor"]]
            regular = {m: ordinary(group, m, continuous=profile == "nominal") for m in METHODS}
            frozen = {m: ordinary(tested, m, "frozen") for m in METHODS}
            outage = ordinary(tested, "Q", "outage")
            tall = insertion(tested, source.TALL)
            close = insertion(tested, source.TALL, True)
            individual = {k: insertion(tested, [k]) for k in (*source.INSERTS, "removed")}
            n, hit = tall["visible"], tall["Q"]["attributed"]
            gate = (all(individual[k]["physical"] > 0 for k in source.INSERTS)
                    and n >= 32 and hit*10 >= n*9 and tall["new_misses"] == 0
                    and 20*regular["Q"]["pauses"] <= regular["Q"]["n"]
                    and frozen["Q"]["pauses"] <= 1 and outage["unknown"] == len(tested))
            out["phases"][profile][phase] = dict(ordinary=regular, frozen=frozen, outage=outage, tall=tall,
                                                 close=close, individual=individual, gate=gate)
    out["wall_ms"] = {m: elapsed([d[k]*1.e-6 for d in decisions])
                      for m, k in (("M", "mask_ns"), ("Q", "wall_ns"))}
    out["front_gpu_ms"] = elapsed([d["gpu_ms"] for d in decisions if d["gpu_ms"] is not None])
    out["n"] = len(decisions)
    out["clipped"] = sum(bool(d["Q"].get("clipped")) for d in decisions)
    phases = [p for group in out["phases"].values() for p in group.values()]
    out["retain"] = bool(valid and all(p["gate"] for p in phases)
                         and any(p["close"]["visible"] for p in phases)
                         and sum(p["tall"]["gains"]-p["tall"]["losses"] for p in phases) >= 4
                         and np.quantile([d["wall_ns"] for d in decisions], .95) <= 40_000_000)
    return out


def export(rows):
    out = csv.writer(sys.stdout, lineterminator="\n")
    features = ("clearance_mm", "valid", "near", "nearer", "largest_patch", "visible")
    out.writerow(("profile", "phase", "index", "scenario", *features, "M", "Q", "M_reason", "votes", "local",
                  "clipped", "mask_ns", "wall_ns", "foreground_event_ms", "cpu_checked", "a_sha16", "b_sha16"))
    for r in rows:
        for name in (source.FULL if r["anchor"] else ("moving",)):
            e = r["fixtures"].get(name, {})
            x = r["decisions"][name]
            a, b = ("removed", "moving") if name == "removed" else ("prior", name)
            out.writerow((r["profile"], r["phase"], r["index"], name, *(e.get(k) for k in features),
                          x["M"]["result"], x["Q"]["result"], x["M"]["reason"], x["Q"].get("votes"),
                          x["Q"].get("local"), x["Q"].get("clipped"), x["mask_ns"], x["wall_ns"], x["gpu_ms"],
                          x["host"], r["hashes"][a][:16], r["hashes"][b][:16]))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("command", choices=("run", "resume", "csv", "report"))
    command = ap.parse_args().command
    info, streams, fixture, old = source.load()
    jobs = source.jobs(streams["phase"])
    if command in ("run", "resume"):
        if mj.__version__ != "4.1.0" or os.environ.get("CX_GPU_GUARDED") != "1":
            raise RuntimeError("Use the authorized CUDA environment")
        worker = Run(streams, fixture)
        study.checked_log(metadata(info, jobs, worker.identity), command == "resume", jobs, worker)
        return
    meta = json.loads((OUT/"manifest.json").read_bytes())
    raw = (OUT/"rows.jsonl").read_bytes()
    rows = list(map(json.loads, raw.splitlines()))
    identity = meta["identity"]
    expected = metadata(info, jobs, identity["spec"]["apparatus"])
    if depthbench.comparable(identity) != depthbench.comparable(expected) or [r["id"] for r in rows] != list(jobs):
        raise ValueError("Changed sources or incomplete panel")
    checks = [validate(r, k, jobs[k], old) for r, k in zip(rows, jobs, strict=True)]
    if command == "csv":
        export(rows)
        return
    result = {k: v for k, v in identity.items() if k != "files"}
    result.update(commit=meta["commit"], start=meta["start"], rows_sha256=study.digest(raw),
                  cpu_s=round(sum(r["cpu_s"] for r in rows), 4), wall_s=round(sum(r["elapsed_s"] for r in rows), 4),
                  setup_s=round(sum(r["setup_s"] for r in rows), 4), peak_kib=max(r["max_rss_kib"] for r in rows),
                  results=evidence(rows, checks))
    print(json.dumps(result, sort_keys=True, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
