"""Compare recorded package stops and replay the stronger rest rule on observed samples."""
from collections import Counter
import argparse
import csv
from datetime import datetime, timezone
import hashlib
import json
import re

from . import cool, heat_cohort, thermal

BASE = thermal.ROOT/".local/cxjobs"
STOP = "2026-12-16T12:08:32.989+00:00"
START = "2026-12-16T01:46:00.000+00:00"


def tail(path):
    """Read only a bounded tail for historical logs. Never load earlier trajectories."""
    with path.open("rb") as f:
        keys = f.readline().decode().strip().split(",")
        if "state" not in keys or "utc" not in keys:
            return []
        if path.stat().st_size>16384:
            f.seek(-16384,2)
            f.readline()
        raw = f.read()
    if not raw.endswith(b"\n") or b",abort," not in raw.splitlines()[-1]:
        return []
    return list(csv.DictReader(raw.decode().splitlines(),fieldnames=keys))


def describe(rows):
    if len(rows)<2 or rows[-1]["state"]!="abort":
        return None
    end,previous = rows[-1],rows[-2]
    if not START<=end["utc"]<=STOP:
        return None
    key = "cpu" if "cpu" in end else "sample_C"
    if float(end[key])<cool.ABORT:
        return None
    t = datetime.fromisoformat(end["utc"])
    def ago(r):
        return (t-datetime.fromisoformat(r["utc"])).total_seconds()
    return dict(utc=end["utc"],kind="device" if key=="cpu" else "native",
                package_C=float(end[key]),previous_C=float(previous[key]),
                prior_state=previous["state"],delta_ms=round(1000*ago(previous),1),
                worker_C=float(end["core_worker"]) if end.get("core_worker") else None,
                supervisor_C=float(end["core_guard"]) if end.get("core_guard") else None,
                recorded_ge85_last_2s=sum(ago(r)<2. and float(r[key])>=85 for r in rows))


def replay(rows):
    """Re-score release eligibility only. A changed pause would change host temperatures."""
    previous = None
    pace = cool.Pace()
    stats = Counter()
    resume_s = None
    first = None
    maximum = 0.
    for row in rows:
        state = row["state"]
        t = float(row["s"])
        temp = float(row["cpu"])
        if previous is not None:
            dt = t-float(previous["s"])
            if not 0<dt<=1. or previous["state"]=="abort":
                raise ValueError("Bad supervisor clock")
            maximum = max(maximum,dt)
            if first and previous["state"]=="run":
                stats["original_run_s"] += dt
                if resume_s is not None and t-dt<resume_s:
                    stats["would_hold_s"] += min(dt,resume_s-(t-dt))
            if temp>=85:
                stats["hot_prior_"+previous["state"]] += 1
            if first:
                pace.hold(dt,previous["state"]=="rest",temp)
        if temp>=85:
            stats["hot"] += 1
            if temp>=cool.ABORT and state!="abort":
                raise ValueError("Strict shutdown missing")
        if row["utc"]>="2026-12-16T12:08:00" and temp>=85:
            if first is None:
                first = row
                pace.hold(0.,True,temp)
            resume_s = t+pace.quiet
            stats["cluster_hot"] += 1
        previous = row
    if not first or previous["utc"]!=STOP or previous["state"]!="abort":
        raise ValueError("Unexpected shutdown or incomplete guard")
    return dict(first_cluster_hot=first["utc"],last=previous["utc"],peak_gpu_C=max(float(r["temp"]) for r in rows),
                samples=len(rows),max_sample_ms=round(1000*maximum,2),min_free_MiB=min(int(r["free"]) for r in rows),
                still_held_at_abort=pace.quiet>0.,**{k:round(v,4) for k,v in stats.items()})


def counters(before,after):
    """Bound changes between separate observers. The counters are per logical CPU."""
    topology = after[0]["cores"]
    t0,t1 = before[-2]["t3"],after[0]["utc"]
    a,b = before[-1]["throttle"],after[0]["throttle"]
    if (topology!=before[0]["cores"] or not t0<datetime.fromisoformat(STOP).timestamp()<t1
            or a!=before[0]["throttle"] or b!=after[-1]["throttle"]
            or set(a)!=set(b) or set(map(int,a))!=set(topology.values())
            or any(a[k]>b[k] for k in a)):
        raise ValueError("Changed throttle counters inside a baseline, clock reset or wrong samples")
    changed = []
    for core,initial in a.items():
        if b[core]!=initial:
            lanes = sorted(int(k) for k,n in topology.items() if n==int(core))
            changed.append(dict(core=int(core),lanes=lanes,observed_lane=lanes[0],delta=b[core]-initial))
    def stamp(t):
        return datetime.fromtimestamp(t,timezone.utc).isoformat(timespec="milliseconds")
    return dict(changed=changed,channels=len(a),last_runtime_sample=stamp(t0),
                first_idle_header=stamp(t1),window_s=round(t1-t0,3))


def gap(basename,other):
    traces = []
    hashes = []
    for folder,name in ((BASE/"heat/runtime",basename),(BASE/"heat",other)):
        if not re.fullmatch(r"[0-9a-f]{32}\.jsonl",name) or (folder/name).resolve()!=folder/name:
            raise ValueError("Use private runtime and idle trace basenames")
        raw = (folder/name).read_bytes()
        traces.append(list(map(json.loads,raw.splitlines())))
        hashes.append(hashlib.sha256(raw).hexdigest())
    before,after = traces
    idle = heat_cohort.cohort([after])
    samples = []
    for r in after[1:-1]:
        if r["p"]<85:
            continue
        active = r["active"]
        busiest = [dict(cpu=int(k),core=after[0]["cores"][k],ticks=n,
                        user=parts[0],nice=parts[1],system=parts[2],irq=parts[3])
                   for k,n in active.items() if n==max(active.values())
                   for parts in (r["components"][k],)]
        channels = r.get("sensors",{})
        samples.append(dict(package_C=r["p"],busiest=busiest,
                            max_sampled_core_C=max(channels.values(),default=None),
                            hottest=[int(k) for k,v in channels.items() if v==max(channels.values())]))
    return dict(**counters(before,after),runtime_sha256=hashes[0],idle_sha256=hashes[1],
                idle=idle,idle_hot=samples,idle_peak_C=after[-1]["peak"],probe_cpu_pct=after[-1]["cpu_pct"])


def summarize():
    events = []
    last = None
    for group in ("device","thermals"):
        for path in (BASE/group).glob("*.csv"):
            if path.resolve()!=path:
                raise ValueError("Redirected guard")
            item = describe(tail(path))
            if item is None:
                continue
            events.append(item)
            if item["utc"]==STOP:
                last = path
    events.sort(key=lambda e:e["utc"])
    if last is None or len({e["utc"] for e in events})!=len(events):
        raise ValueError("Missing or repeated incident")
    with last.open() as f:
        onset = replay(list(csv.DictReader(f)))
    return dict(incidents=events,recorded_after_rest=sum(e["prior_state"]=="rest" for e in events),
                with_worker_channel=sum(e["worker_C"] is not None for e in events),
                guard_sha256=hashlib.sha256(last.read_bytes()).hexdigest(),onset=onset)


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runtime")
    parser.add_argument("idle")
    args = parser.parse_args()
    print(json.dumps(dict(**summarize(),gap=gap(args.runtime,args.idle)),
                     sort_keys=True,allow_nan=False,indent=2))
