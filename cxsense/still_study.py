"""Check a supplementary stationarity veto against exact public depth pairs."""
import argparse
import csv
from dataclasses import asdict
import json
from math import pi
import os
import sys
from time import perf_counter_ns
from unittest.mock import patch

import mujoco as mj
import numpy as np

from robot import home, home_view
from robot.ledger import canonical

from . import optics, paircast, pairs, reverse, stats, still, study

BATCH = "cxview05"
OUT = study.SCRATCH/BATCH
NEW = {"ahead": (.2,0.,pi), "astern": (-.2,0.,pi), "creep": (.08,0.,0.),
       "creep_back": (-.08,0.,0.), "spin": (0.,12.,0.), "spin_back": (0.,-12.,0.),
       "still_zero": (0.,0.,0.), "still_half": (0.,0.,pi)}
TRAVEL = ("moving","reverse","right_turn","back_left")
STATIC = ("nominal","drift","glare","glass","dusk","vibration","still_zero","still_half")
FILES = (*paircast.FILES, "cxview01.csv", "cxview03.json", "cxview04.json",
         "still.py", "still_study.py", "still_protocol.md")
MOTION = "background_motion"
UNKNOWN = "no_static_reference"
CLEAR = "clear"


def jobs():
    _, key, rows, _ = paircast.checked()
    report = json.loads((study.ROOT/"cxsense/cxview04.json").read_bytes())
    if (key != report["rows_sha256"] or not report["accelerate_unmasked"]
            or not all(r["verified"] for r in rows)):
        raise ValueError("Require a verified primary depth path")
    archive = {r["id"]: r for r in rows}
    todo = {}
    for c in study.requests():
        head = f"{c['task']}/{c['cell']}/"
        for p in (*study.profiles(c), *reverse.VARIANTS, *NEW):
            prior = archive[head+("nominal" if p in NEW else p)]
            todo[head+p] = (len(todo), c, p, prior)
    if len(todo) != 1310:
        raise ValueError("Changed request inventory")
    return key, todo


def metadata(key, device):
    files = [study.ROOT/"cxsense"/p for p in FILES]
    spec = dict(controls=key, device=device, extra={p:list(v) for p,v in NEW.items()})
    return study.identity(BATCH, spec, files)


def group(c, profile):
    return profile in NEW and c["cell"] == "nominal"


def accelerated(renderer, m, v, seed, slot, profile):
    """cxview04 ray adapter with CPU-only masked secondaries, no label in the detector."""
    meter = paircast.Meter(renderer)
    with patch.object(mj, "mj_multiRay", meter):
        frame = reverse.capture(m, v, seed, slot, profile)
    return frame, dict(cuda=frame.digest, cuda_ns=meter.ns, rays=sum(map(len,meter.distance)),
                       secondary=meter.secondary, secondary_ns=meter.secondary_ns, calls=len(meter.distance))


def test_reference(status, prior):
    for method in ("T","TV"):
        refusal = prior["reports"][method]["refusal"]
        expected = refusal if refusal in (MOTION,UNKNOWN) else CLEAR
        if status["reference"] != expected:
            raise ValueError("Different incumbent motion decision")


class Trial:
    def __init__(self):
        if os.environ.get("CX_GPU_GUARDED") != "1":
            raise RuntimeError("Use the device supervisor")
        from .raykernels import Renderer
        self.renderer = Renderer()

    def __call__(self, i, c, p, prior):
        room = home_view.environment(c)
        with optics.rig("pair"):
            _, m, v, xml = home_view.initial(c,room)
        if (study.digest(xml.encode()) != prior["xml_sha256"] or home.state_hash(v) != prior["initial_sha256"]
                or study.digest(canonical(room).encode()) != prior["room_sha256"]):
            raise ValueError("Different rig, geometry or reset")
        frames, checks = [], {}
        groups = m.geom_group.copy()
        with patch.dict(reverse.VARIANTS, NEW):
            for j, slot in enumerate(("R","R2")):
                if group(c,p):
                    f, check = paircast.frame(self.renderer,m,v,c["seed"],slot,p,(i+j)%2 == 1)
                    if not paircast.valid(check):
                        raise ValueError("Unverified diagnostic frame")
                else:
                    f, check = accelerated(self.renderer,m,v,c["seed"],slot,p)
                if p not in NEW and prior["tests"][slot]["cuda"] != f.digest:
                    raise ValueError("Unmatched control frame")
                frames.append(f)
                checks[slot] = check
        if not np.array_equal(m.geom_group,groups) or home.state_hash(v) != prior["initial_sha256"]:
            raise ValueError("Acquisition changed the scene")
        start = perf_counter_ns()
        status = asdict(still.check(*frames))
        elapsed = perf_counter_ns()-start
        if p not in NEW:
            test_reference(status,prior)
        return dict(task=c["task"], cell=c["cell"], profile=p, tests=checks, status=status, ns=elapsed)


def audit():
    key, todo = jobs()
    manifest = json.loads((OUT/"manifest.json").read_bytes())
    prior = manifest["identity"]
    data = (OUT/"rows.jsonl").read_bytes()
    rows = list(map(json.loads,data.splitlines()))
    if (prior != metadata(key,prior["spec"]["device"]) or [r["id"] for r in rows] != list(todo)
            or not data.endswith(b"\n")):
        raise ValueError("Changed implementation, source or inventory")
    for row, (i,c,p,original) in zip(rows,todo.values(),strict=True):
        status = row["status"]
        if ((row["task"],row["cell"],row["profile"]) != (c["task"],c["cell"],p)
                or row["ns"] <= 0 or set(row["tests"]) != {"R","R2"}
                or status["reference"] not in (CLEAR,MOTION,UNKNOWN)
                or status["decision"] not in (status["reference"],MOTION)
                or (status["decision"] != status["reference"] and
                    (status["reference"] != CLEAR or abs(status["sign"]) != 1 or status["supported"] < 2))):
            raise ValueError("Unmatched or invalid veto")
        if p not in NEW:
            test_reference(status,original)
        for j, slot in enumerate(("R","R2")):
            frame = row["tests"][slot]
            if (frame["rays"] != 512*384 or frame["cuda_ns"] <= 0
                    or frame["calls"] != (16 if p in NEW or p in (*TRAVEL,"vibration") else 1)
                    or (p not in NEW and original["tests"][slot]["cuda"] != frame["cuda"])
                    or (group(c,p) and (not paircast.valid(frame) or frame["cuda_first"] != ((i+j)%2 == 1)))):
                raise ValueError("Invalid frame evidence")
    return manifest,study.digest(data),rows,todo


def impact(sample, todo, method):
    def old(r):
        return todo[r["id"]][-1]["reports"][method]
    def keep(r):
        return r["status"]["decision"] == CLEAR
    def hit(r):
        return old(r)["scene"]
    def scores(after):
        return {(r["task"],r["cell"]):hit(r) and (not after or keep(r)) for r in sample}
    return dict(accepted=sum(old(r)["accepted"] and keep(r) for r in sample),
                wrong=sum(old(r)["accepted"] and not hit(r) and keep(r) for r in sample),
                scene=stats.paired(scores(True),scores(False)))


def decide(profiles):
    def pauses(p):
        return profiles[p]["motion"]["after"]
    misses = [p for p in (*TRAVEL,"ahead","astern") if pauses(p) < 72]
    moving = [p for p in TRAVEL if any(profiles[p][m]["accepted"] for m in ("T","TV"))]
    alarms = [p for p in STATIC if profiles[p]["motion"]["gains"] > 2 or
              (p == "nominal" and pauses(p) > 2)]
    losses = [p for p in ("nominal","dusk") if any(profiles[p][m]["scene"]["losses"] for m in ("T","TV"))]
    return dict(advance=not (misses or moving or alarms or losses), low_detection=misses,
                travel_acceptances=moving, false_alarms=alarms, static_losses=losses)


def report(rows,todo):
    profiles = {}
    for p in (*pairs.VARIANTS, *NEW):
        sample = [r for r in rows if r["profile"] == p]
        if len(sample) != (35 if p == "glass" else 75):
            raise ValueError("Unexpected profile size")
        def alarm(key):
            return {(r["task"],r["cell"]):r["status"][key] == MOTION for r in sample}
        result = dict(motion=stats.paired(alarm("decision"),alarm("reference")),
                      unknown=sum(r["status"]["decision"] == UNKNOWN for r in sample),
                      clear=sum(r["status"]["decision"] == CLEAR for r in sample),
                      latency_ms=stats.elapsed([r["ns"]/1.e6 for r in sample]))
        if p not in NEW:
            result.update({m:impact(sample,todo,m) for m in ("T","TV")})
        profiles[p] = result
    frames = [v for r in rows for v in r["tests"].values()]
    verified = [f for f in frames if "cpu_ns" in f]
    if len(verified) != 240:
        raise ValueError("Unexpected paired subset")
    return dict(profiles=profiles,decision=decide(profiles),seconds=sum(r["elapsed_s"] for r in rows),
                cpu_s=sum(r["cpu_s"] for r in rows),peak_kib=max(r["max_rss_kib"] for r in rows),
                frames=len(frames), queries=sum(f["calls"] for f in frames),
                rays=sum(f["rays"] for f in frames),cuda_s=sum(f["cuda_ns"] for f in frames)/1.e9,
                paired=dict(frames=len(verified),max_m=max(f["max_m"] for f in verified),
                            labels=sum(f["label"] for f in verified),
                            cpu_s=sum(f["cpu_ns"] for f in verified)/1.e9,
                            cuda_s=sum(f["cuda_ns"] for f in verified)/1.e9))


def export(rows):
    out = csv.writer(sys.stdout,lineterminator="\n")
    keys = ("reference","decision","supported","sign")
    out.writerow(("task","cell","profile",*keys,"ns","right_digest16","preceding_digest16"))
    for r in rows:
        out.writerow((r["task"],r["cell"],r["profile"],*(r["status"][k] for k in keys),r["ns"],
                      *(r["tests"][k]["cuda"][:16] for k in ("R","R2"))))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command",choices=("smoke","run","resume","report","csv"))
    cmd = parser.parse_args().command
    if mj.__version__ != "4.1.0" or len(os.sched_getaffinity(0)) != 1:
        raise RuntimeError("Use the modern supervisor")
    if cmd in ("report","csv"):
        if os.environ.get("CUDA_VISIBLE_DEVICES") != "":
            raise RuntimeError("Hide the GPU for the report")
        manifest,digest,rows,todo = audit()
        if cmd == "csv":
            export(rows)
        else:
            print(json.dumps(dict(batch=BATCH,source=manifest["commit"],rows_sha256=digest,
                                  files_sha256=manifest["identity"]["files_sha256"],**report(rows,todo)),
                             sort_keys=True,indent=2,allow_nan=False))
        return
    key,todo = jobs()
    run = Trial()
    for profile in ("glass","moving","ahead"):
        run(*next(v for v in todo.values() if v[2] == profile))
    if cmd != "smoke":
        study.checked_log(metadata(key,run.renderer.info),cmd == "resume",todo,run)


if __name__ == "__main__":
    main()
