"""Matched frame spacing on public depth pairs with the prior motion veto frozen."""
import argparse
import csv
from dataclasses import asdict
import json
import os
import sys
from time import perf_counter_ns
from unittest.mock import patch

import mujoco as mj
import numpy as np

from robot import home, home_view
from robot.ledger import canonical
from . import lag, optics, paircast, pairs, reverse, stats, still_study as base, study

BATCH = "cxview06"
OUT = study.SCRATCH/BATCH
FILES = (*base.FILES,"cxview05.json","lag.py","span.py","span_protocol.md")
PROFILES = (*pairs.VARIANTS,*base.NEW)
TRAVEL = tuple(p for p in PROFILES if p not in base.STATIC)


def jobs():
    _, key, rows, source = base.audit()
    summary = json.loads((study.ROOT/"cxsense/cxview05.json").read_bytes())
    if key != summary["rows_sha256"] or not summary["decision"]["advance"]:
        raise ValueError("Require the original full veto study")
    todo = {}
    counter = 0
    for row in rows:
        r = row["id"]
        _,case,p,origin = source[r]
        matched = case["cell"] == "nominal"
        todo[r] = (case,p,row,origin,counter if matched else None)
        counter += int(matched)
    if counter != 262 or len(todo) != 1310 or len(TRAVEL) != 10:
        raise ValueError("Unexpected temporal inventory")
    return key,todo


def metadata(binding,device):
    return study.identity(BATCH,dict(binding=binding,device=device,lag=lag.LAG),
                          [study.ROOT/"cxsense"/name for name in FILES])


def frame_ok(proof, profile, order):
    paired = order is not None
    return (proof["cuda_ns"]>0 and proof["rays"]==512*384 and
            proof["calls"]==(16 if profile in lag.ROLLING else 1) and
            paired==("cpu_ns" in proof) and
            (not paired or (proof["cuda_first"]==bool(order%2) and paircast.valid(proof))))


class Trial:
    def __init__(self):
        if os.environ.get("CX_GPU_GUARDED") != "1":
            raise RuntimeError("Require device supervisor")
        from .raykernels import Renderer
        self.renderer = Renderer()

    def __call__(self,case,p,prior,origin,order):
        world = home_view.environment(case)
        with optics.rig("pair"):
            _,m,v,xml = home_view.initial(case,world)
        if (study.digest(xml.encode())!=origin["xml_sha256"] or home.state_hash(v)!=origin["initial_sha256"]
                or study.digest(canonical(world).encode())!=origin["room_sha256"]):
            raise ValueError("Changed optical input")
        group = m.geom_group.copy()
        seed = case["seed"]
        frames, proof = [], {}
        with patch.dict(reverse.VARIANTS,base.NEW):
            for slot in ("R","R2"):
                f,z = base.accelerated(self.renderer,m,v,seed,slot,p)
                if f.digest != prior["tests"][slot]["cuda"]:
                    raise ValueError("Older study images changed")
                frames.append(f)
                proof[slot] = z
        # The meter handles masked secondaries identically to cxview04.
        with patch.object(reverse,"capture",lag.capture):
            if order is None:
                f,z = base.accelerated(self.renderer,m,v,seed,lag.OLDER,p)
            else:
                f,z = paircast.frame(self.renderer,m,v,seed,lag.OLDER,p,bool(order%2))
        if (not frame_ok(z,p,order) or not np.array_equal(m.geom_group,group)
                or home.state_hash(v)!=origin["initial_sha256"]):
            raise ValueError("Unverified older exposure or state change")
        proof[lag.OLDER] = z
        start = perf_counter_ns()
        a,b,decision = lag.compare(*frames,f)
        elapsed = perf_counter_ns()-start
        if asdict(a)!=prior["status"]:
            raise ValueError("Changed short decision")
        return dict(task=case["task"],cell=case["cell"],profile=p,proof=proof,
                    short=asdict(a),long=asdict(b),both=decision,ns=elapsed)


def audit():
    key,todo = jobs()
    header = json.loads((OUT/"manifest.json").read_bytes())
    meta = header["identity"]
    raw = (OUT/"rows.jsonl").read_bytes()
    rows = list(map(json.loads,raw.splitlines()))
    if (meta!=metadata(key,meta["spec"]["device"]) or not raw.endswith(b"\n")
            or [r["id"] for r in rows]!=list(todo)):
        raise ValueError("Changed study, incomplete observations or reordered rows")
    for r,(case,p,prior,_,order) in zip(rows,todo.values(),strict=True):
        if (r["short"]!=prior["status"] or r["ns"]<=0 or
                (r["task"],r["cell"],r["profile"])!=(case["task"],case["cell"],p)
                or r["both"]!=lag.combine(r["short"]["decision"],r["long"]["decision"])
                or set(r["proof"])!={"R","R2","R4"} or not frame_ok(r["proof"]["R4"],p,order)
                or any(r["proof"][s]["cuda"]!=prior["tests"][s]["cuda"] or
                       not frame_ok(r["proof"][s],p,None) for s in ("R","R2"))):
            raise ValueError("Status or optical history changed")
    return header,study.digest(raw),rows,todo


def profile(rows,todo):
    def decisions(r):
        return (r["short"]["decision"],r["long"]["decision"],r["both"])
    groups = [dict(zip(("short","long","both"),decisions(r))) for r in rows]
    def alarms(name):
        return {(r["task"],r["cell"]):d[name]==base.MOTION for r,d in zip(rows,groups,strict=True)}
    changed = [r for r in rows if r["short"]["decision"]==base.CLEAR and r["both"]!=base.CLEAR]
    losses = {}
    if rows[0]["profile"] not in base.NEW:
        for label in ("T","TV"):
            losses[label] = sum(todo[r["id"]][3]["reports"][label]["scene"] for r in changed)
    return dict(vs_short={k:stats.paired(alarms(k),alarms("short")) for k in ("long","both")},
                extra=len(changed),lost_scenes=losses,
                clear=sum(r["both"]==base.CLEAR for r in rows),
                unknown=sum(r["both"]==base.UNKNOWN for r in rows),
                latency_ms=stats.elapsed([r["ns"]/1.e6 for r in rows]))


def decide(profiles):
    if set(profiles)!=set(PROFILES) or any(v["vs_short"]["both"]["n"]!=(35 if p=="glass" else 75)
                                          for p,v in profiles.items()):
        raise ValueError("Missing profile")
    misses = [p for p in TRAVEL if profiles[p]["vs_short"]["both"]["after"]<72]
    alarms = [p for p in base.STATIC if profiles[p]["extra"]>2 or
              (p=="nominal" and profiles[p]["vs_short"]["both"]["after"]>2)]
    lost = [p for p in ("nominal","dusk") if any(profiles[p]["lost_scenes"][m] for m in ("T","TV"))]
    return dict(low_detection=misses,false_alarms=alarms,static_losses=lost,
                advance=not (misses or alarms or lost))


def report(rows,todo):
    profiles = {p:profile([r for r in rows if r["profile"]==p],todo) for p in PROFILES}
    frames = [v for r in rows for v in r["proof"].values()]
    ref = [f for f in frames if "cpu_ns" in f]
    if (len(ref)!=262 or sum(f["cuda_first"] for f in ref)!=131 or
            not all(paircast.valid(f) for f in ref)):
        raise ValueError("Missing paired exposure")
    return dict(profiles=profiles,decision=decide(profiles),seconds=sum(r["elapsed_s"] for r in rows),
                cpu_s=sum(r["cpu_s"] for r in rows),peak_kib=max(r["max_rss_kib"] for r in rows),
                exposures=len(frames),rays=sum(f["rays"] for f in frames),
                primary_cuda_s=sum(f["cuda_ns"] for f in frames)/1.e9,
                paired=dict(n=len(ref),max_m=max(f["max_m"] for f in ref),labels=sum(f["label"] for f in ref),
                            cpu_s=sum(f["cpu_ns"] for f in ref)/1.e9,cuda_s=sum(f["cuda_ns"] for f in ref)/1.e9))


def export(rows):
    out = csv.writer(sys.stdout,lineterminator="\n")
    out.writerow(("task","cell","profile","short","long","both","ns","r16","r2_16","r4_16"))
    for r in rows:
        out.writerow((r["task"],r["cell"],r["profile"],r["short"]["decision"],r["long"]["decision"],
                      r["both"],r["ns"],*(r["proof"][k]["cuda"][:16] for k in ("R","R2","R4"))))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command",choices=("smoke","run","resume","report","csv"))
    cmd = parser.parse_args().command
    if mj.__version__!="4.1.0" or len(os.sched_getaffinity(0))!=1:
        raise RuntimeError("Use the isolated modern environment")
    if cmd in ("report","csv"):
        if os.environ.get("CUDA_VISIBLE_DEVICES")!="":
            raise RuntimeError("Hide GPU to report")
        header,digest,rows,todo = audit()
        if cmd=="report":
            print(json.dumps(dict(batch=BATCH,source=header["commit"],rows_sha256=digest,
                                  files_sha256=header["identity"]["files_sha256"],**report(rows,todo)),
                             sort_keys=True,allow_nan=False,indent=2))
        else:
            export(rows)
        return
    key,todo = jobs()
    run = Trial()
    for p in ("nominal","glass","dusk","reverse","creep","spin"):
        run(*next(v for v in todo.values() if v[1]==p and v[-1] is not None))
    if cmd!="smoke":
        study.checked_log(metadata(key,run.renderer.info),cmd=="resume",todo,run)


if __name__=="__main__":
    main()
