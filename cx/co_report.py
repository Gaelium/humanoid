"""Summarize the original device and CPU clocks over aligned intervals. No simulation."""
from bisect import bisect_right
from collections import defaultdict
import csv
from datetime import datetime, timezone
from io import StringIO
import json
from math import isfinite
from pathlib import Path
import sys

from .co_run import JOBS,require
from .reference import sha

NATIVE = JOBS/"thermals/cx.launch-2cc4d99837dc4b3594206ab8d7fb452b.csv"


def read(file):
    require(file.resolve()==file)
    return file.read_bytes()


def parse(data):
    rows = list(csv.DictReader(StringIO(data.decode())))
    for r in rows:
        r["utc"] = datetime.fromisoformat(r["utc"]).timestamp()
        for k in r.keys()-{"state","utc"}:
            r[k] = float(r[k])
            require(isfinite(r[k]))
        require(r["state"] in ("rest","run") and r["foreign"]==r["locked"]==0
                and r["throttle_guard"]==r["throttle_worker"]==0 and
                0<r["temp"]<74 and r["free"]>=2304 and 0<r["core_worker"]<76 and
                0<r["core_guard"]<94 and 0<r["cpu"]<85 and 0<=r["util"]<=100)
    require(len(rows)>1 and max(r["worker"] for r in rows)>0)
    for a,b in zip(rows,rows[1:]):
        delta = b["s"]-a["s"]
        require(0.<delta<=1.001 and 0<b["utc"]-a["utc"] and abs(b["utc"]-a["utc"]-delta)<.05)
    return rows


def activity(rows,start,end):
    require(rows[0]["utc"]<=start<end<=rows[-1]["utc"])
    sums = defaultdict(float)
    for a,b in zip(rows,rows[1:]):
        dt = min(b["utc"],end)-max(a["utc"],start)
        if dt<=0:
            continue
        sums["time"] += dt
        for k in ("util","power","bandwidth"):
            sums[k] += dt*a[k]
        sums["running"] += dt*(a["state"]=="run")
        sums["allocated"] += dt*(a["worker"]>0)
    require(abs(sums["time"]-(end-start))<.01)
    return dict(mean_GPU_pct=sums["util"]/sums["time"],mean_W=sums["power"]/sums["time"],
                mean_bandwidth_pct=sums["bandwidth"]/sums["time"],
                allocated_s=sums["allocated"],unsuspended_s=sums["running"])


def align(samples):
    """The first clock is written after signalling. Use elapsed time measured before signalling."""
    from statistics import median
    offsets = [u-t for u,t,*_ in samples]
    anchor = median(offsets)
    lag = max(abs(o-anchor) for o in offsets)
    require(lag<=.25 and all(a[0]<b[0] and a[1]<b[1] and a[2]<=b[2]
             for a,b in zip(samples,samples[1:])),"Unreliable native clock correlation")
    return [(anchor+t,t,*rest) for u,t,*rest in samples],lag


def native(log,begin,end,*,monotonic=False):
    """Use the original change-of-state clock, including any native rest in either window."""
    margin = begin-(end-begin)
    t = []
    with log.open("rb") as stream:
        # Read one local slice, tolerating a growing guard file.
        size = stream.seek(0,2)
        pos = max(0,size-3_000_000)
        while True:
            stream.seek(pos)
            stream.readline()
            first = stream.readline()
            if not pos or datetime.fromisoformat(first.split(b",")[0].decode()).timestamp()<=margin:
                break
            pos = max(0,pos-3_000_000)
        stream.seek(pos)
        stream.readline()
        for line in stream:
            if not line.endswith(b"\n"):
                break
            utc,elapsed,temp,mode,rest,peak = line.decode().strip().split(",")
            stamp = datetime.fromisoformat(utc).timestamp()
            t.append((stamp,float(elapsed),float(rest),mode,float(temp)))
            if stamp>end:
                break
    if monotonic:
        t,lag = align([r for r in t if margin-6.<=r[0]<=end+6.])
    stamps = [r[0] for r in t]
    require(stamps[0]<=margin and stamps[-1]>=end,"Wait for native interval coverage")
    def at(stamp):
        i = bisect_right(stamps,stamp)-1
        utc,s,rest,mode,_ = t[i]
        require(mode in ("run","rest") and 0<=stamp-utc<5.5)
        return s-rest+(stamp-utc)*(mode=="run")
    def measure(a,b):
        subset = [r for r in t if a<=r[0]<=b]
        require(subset and all(0<q[0]-p[0]<5.5 and abs(q[0]-p[0]-q[1]+p[1])<.05
                               for p,q in zip(subset,subset[1:])))
        return dict(unsuspended_pct=100.*(at(b)-at(a))/(b-a),
                    peak_logged_C=max(r[4] for r in subset),transitions=len(subset))
    prior,overlap = measure(margin,begin),measure(begin,end)
    result = dict(prior=prior,overlap=overlap,change_pp=overlap["unsuspended_pct"]-prior["unsuspended_pct"])
    if monotonic:
        result.update(clock="elapsed",max_offset_deviation_ms=1000.*lag)
    return result


def plate(result,rows):
    require(result["task"]=="plate" and result["policy"]["policy"]=="block"
            and result["additional_task_rows"]==0 and [r["factor"] for r in result["records"]]==[1,2,2,1])
    phases = []
    for r in result["records"]:
        require(r["worlds"]==64*r["factor"]*24 and r["steps"]==20*r["worlds"]
                and r["end"]>r["begin"] and len(r["times"])==24 and 0<=r["within"]<=r["worlds"]
                and r["all_within"]==(r["within"]==r["worlds"]) and
                abs(sum(s["integrate_s"] for s in r["times"])-r["event_s"])<1.e-6)
        phases.append(dict(**{k:v for k,v in r.items() if k not in ("begin","end","times")},
                           **activity(rows,r["begin"],r["end"])))
    ratios = {}
    for factor in (1,2):
        group = [p for p in phases if p["factor"]==factor]
        total = sum(p["wall_s"] for p in group)
        count = sum(p["worlds"] for p in group)
        ratios[str(64*factor)] = dict(worlds=count,worlds_s=count/total,steps_s=20*count/total,
            cpu_pct=100*sum(p["cpu_s"] for p in group)/total,
            GPU_pct=sum(p["wall_s"]*p["mean_GPU_pct"] for p in group)/total,
            event_pct=100*sum(p["event_s"] for p in group)/total,wall_s=total)
    return dict(phases=phases,rates=ratios,reference=result["reference"],
                speedup=ratios["128"]["worlds_s"]/ratios["64"]["worlds_s"],
                valid=all(p["all_within"] for p in phases),
                worlds=sum(p["worlds"] for p in phases),within=sum(p["within"] for p in phases))


def report(folder):
    start = json.loads(read(folder/"start.json"))
    end = json.loads(read(folder/"end.json"))
    raw = read(folder/"device.csv")
    record = read(folder/"result.json")
    result = json.loads(record)
    require(sha(raw)==end["guard"] and sha(record)==end["result"] and
            result["states_sha256"]==sha(read(folder/"states.npz")))
    rows = parse(raw)
    a,b = rows[0]["utc"],rows[-1]["utc"]
    cost = activity(rows,a,b)
    duration = end["stop"]-start["start"]
    require(0.<duration<=start["timeout"]+1. and 0<=duration-(b-a)<=2.)
    cpu = native(NATIVE,a,b)
    measured = plate(result,rows)
    share = 100*end["cpu_ns"]*1.e-9/duration
    eligible = measured["valid"] and share<=12.5 and cpu["change_pp"]>=-2.
    return dict(batch=result["batch"],task=result["task"],files=start["files"],first=start["first"],
                elapsed_s=duration,observed_s=b-a,observed_process_pct=share,native=cpu,
                begin_utc=datetime.fromtimestamp(a,timezone.utc).isoformat(),
                peak_worker_MiB=max(r["worker"] for r in rows),min_free_MiB=min(r["free"] for r in rows),
                peak_GPU_C=max(r["temp"] for r in rows),peak_package_C=max(r["cpu"] for r in rows),
                peak_core_C=max(r["core_worker"] for r in rows),peak_GPU_pct=max(r["util"] for r in rows),
                eligible=eligible,larger_batch=eligible and measured["speedup"]>=1.1,
                guard_sha256=end["guard"],result_sha256=end["result"],**cost,**measured)


if __name__=="__main__":
    name, = sys.argv[1:]
    require(Path(name).name==name and name.startswith("plate-"))
    print(json.dumps(report(JOBS/"cxdual01"/name),indent=2,sort_keys=True,allow_nan=False))
