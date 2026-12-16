"""Join bounded process observations with a completed cloth continuation and its duty cycle."""
import csv
from collections import Counter
from datetime import datetime
from io import StringIO
import json
import math
import re
from statistics import mean, median
import sys

from . import cool, heat_runtime_report as runtime
from .heat_probe import OUT
from .reference import ROOT, sha


def phase(rows,*,aborted=False):
    """A sample precedes its guard action. Include every high, even without a probe."""
    groups = {k:[] for k in ("runnable","recent","resting")}
    events = []
    previous = None
    last_run = 0.
    if not rows:
        raise ValueError("Empty guard")
    for i,g in enumerate(rows):
        t = float(g["s"])
        dt = t-(float(previous["s"]) if previous else 0.)
        allowed = ("abort",) if aborted and i+1==len(rows) else ("run","rest")
        if not 0<dt<=1. or g["state"] not in allowed or int(g["foreign"]) or int(g["locked"]):
            raise ValueError("Unfinished or inconsistent device guard")
        running = previous is None or previous["state"]=="run"
        if running:
            last_run = t
        kind = "runnable" if running else "resting" if t-last_run>=2. else "recent"
        row = dict(cpu=float(g["cpu"]),worker=float(g["core_worker"]),gpu=int(g["temp"]),dt=dt)
        groups[kind].append(row)
        if row["cpu"]>=runtime.ALERT:
            if not events or t-events[-1]["last_s"]>1.:
                events.append(dict(utc=g["utc"],first_phase=kind,rest_before_s=round(t-last_run,4),
                                   readings=0,peak_C=0.,worker_C=0.,gpu_C=0))
            e = events[-1]
            e.update(last_s=t,readings=e["readings"]+1,peak_C=max(e["peak_C"],row["cpu"]),
                     worker_C=max(e["worker_C"],row["worker"]),gpu_C=max(e["gpu_C"],row["gpu"]))
        previous = g
    def stats(values):
        if not values:
            return None
        seconds = sum(r["dt"] for r in values)
        p = sorted(r["cpu"] for r in values)
        return dict(seconds=round(seconds,3),samples=len(p),high=sum(x>=runtime.ALERT for x in p),
                    warm=sum(x>=76 for x in p),p95_C=p[math.ceil(.95*len(p))-1],peak_C=p[-1],
                    worker_mean_C=round(mean(r["worker"] for r in values),2),
                    worker_peak_C=max(r["worker"] for r in values),gpu_peak_C=max(r["gpu"] for r in values))
    return dict(phases={k:stats(v) for k,v in groups.items()},episodes=events)


def activity(trace,*,until=None):
    """Do not attribute all ticks on the pinned logical CPU to one process."""
    head = trace[0]
    rows = [r for r in trace[1:-1] if "t2" in r and (until is None or r["t3"]<=until)]
    seconds = sum(r["t2"]-r["t0"] for r in rows)
    ticks = [sum(r["lanes"].get("28",[0]*4)[j] for r in rows) for j in range(4)]
    if seconds<=0 or sum(ticks)<0 or head["hz"]<=0:
        raise ValueError("Invalid CPU exposure")
    return dict(cpu=28,physical_core=head["cores"]["28"],seconds=round(seconds,3),
                busy_ticks=ticks,busy_pct=round(100*sum(ticks)/(head["hz"]*seconds),3))


def preceding(trace,selected):
    """Same monitored groups and bin count, working back to the last census change."""
    def group(r):
        return frozenset((name,pid) for name,pid,_ in r["ticks"])
    def rate(rows):
        elapsed = sum(r["t2"]-r["t0"] for r in rows)
        if elapsed<=0:
            raise ValueError("Empty processor interval")
        values = Counter()
        for r in rows:
            for name,_,ticks in r["ticks"]:
                if name in ("python","code","codex"):
                    values[name] += ticks
            for key,lanes in (("worker_lane",("28",)),("physical_20",("10","11"))):
                values[key] += sum(sum(r["lanes"].get(k,[])) for k in lanes)
        return {k:n/elapsed for k,n in values.items()}
    signature = group(selected[-1])
    if any(group(r)!=signature for r in selected) or any(
            a["t2"]!=b["t0"] for a,b in zip(selected,selected[1:])):
        return None
    current = rate(selected)
    prior = []
    end = selected[0]["t0"]
    pending = []
    for r in reversed(trace):
        if "t2" not in r or r["t0"]>=end:
            continue
        if r["t2"]!=end or group(r)!=signature or selected[0]["t0"]-r["t0"]>60:
            break
        pending.append(r)
        end = r["t0"]
        if len(pending)==len(selected):
            prior.append(rate(pending))
            pending = []
    if not prior:
        return None
    return dict(count=len(prior),bins=len(selected),ticks_per_s={
        k:dict(current=round(x,2),median=round(median(v[k] for v in prior),2),
               peak=round(max(v[k] for v in prior),2),at_least_current=sum(v[k]>=x for v in prior))
        for k,x in current.items()})


def inspect_interval(trace,rows,end,seconds=1.2):
    """Include only complete counter intervals preceding the supervisor timestamp."""
    head = trace[0]
    selected = [r for r in trace if "t0" in r and end-seconds<=r["t0"] and r["t3"]<=end]
    sensors = [g for g in rows if end-seconds<=datetime.fromisoformat(g["utc"]).timestamp()<=end]
    if not selected or not sensors:
        raise ValueError("Unobserved interval")
    lanes = (10,11,24,28)
    total,threads,groups = Counter(),Counter(),Counter()
    for r in selected:
        for cpu in lanes:
            for i,n in enumerate(r["lanes"].get(str(cpu),[])):
                total[cpu,i] += n
        for name,_,n in r["ticks"]:
            groups[name] += n
        for name,pid,tid,role,cpu,moved,delta in r["used"]:
            if cpu in lanes:
                threads[cpu,name,role,bool(moved)] += delta
    return dict(covered_s=round(sum(r["t2"]-r["t0"] for r in selected),4),
                prior=preceding(trace,selected),
                cpu_ticks={k:[total[k,i] for i in range(4)] for k in lanes},
                processes=dict(groups.most_common(8)),unit_hz=head["hz"],
                threads=[dict(last_cpu=k,process=name,role=role,moved=moved,ms=round(value/1.e6,3))
                         for (k,name,role,moved),value in threads.most_common() if value>=1.e6],
                package_peak_C=max(float(r["cpu"]) for r in sensors),
                worker_peak_C=max(float(r["core_worker"]) for r in sensors),
                gpu_peak_C=max(float(r["temp"]) for r in sensors),
                samples=len(sensors),run_requests=sum(r["state"]=="run" for r in sensors))


def interruption(cell,guard,raw):
    from cxcloth.run_records import reconcile
    from .sustained import minutes
    candidates = [p for p in (ROOT/".local/cx01/jobs").glob(f"gpu-cloth-block-{cell}-full-resume-*.log")
                  if p.resolve()==p and guard in p.read_text()]
    path, = candidates
    log = path.read_text()
    receipt, = re.findall(r"^Device measurements (.+)$",log,re.M)
    status = json.loads(receipt)
    reconcile(raw,status)
    if (status["exit"]!=-9 or not status["light"] or "Host throttle counters changed" not in log
            or any(item not in log for item in ("(10, 20, 1)","(11, 20, 1)"))):
        raise ValueError("Unknown stop")
    return dict(**status,intervals=minutes(log,"cloth",5,status["elapsed_s"]),
                log_sha256=sha(path.read_bytes()))


def report(guard,observers):
    if not re.fullmatch(r"cloth-block-(deep|both|stagger|aim)8-full-resume-[0-9a-f]{32}\.csv",guard):
        raise ValueError("Require a closed R8 continuation")
    filename = OUT.parent/"device"/guard
    if filename.resolve()!=filename:
        raise ValueError("Invalid guard path")
    raw = filename.read_bytes()
    cell = guard.split("-")[2]
    run = interruption(cell,guard,raw)
    rows = list(csv.DictReader(StringIO(raw.decode())))
    times = [(datetime.fromisoformat(g["utc"]).timestamp(),float(g["cpu"]),g["state"]) for g in rows]
    data = phase(rows,aborted=True)
    full = run["intervals"]
    if (len(rows)<full["samples"] or abs(float(rows[-1]["s"])-run["elapsed_s"])>1.
            or sum(e["readings"] for e in data["episodes"])<full["possible_work_high_samples"]+
               full["suspended_high_samples"]):
        raise ValueError("Inconsistent guard and interval counts")
    sections = []
    until = times[0][0]
    for name in observers:
        path = OUT/"runtime"/name
        if not re.fullmatch("[0-9a-f]{32}\\.jsonl",name) or path.resolve()!=path:
            raise ValueError("Use local observer basenames only")
        stream = path.read_bytes()
        trace = list(map(json.loads,stream.splitlines()))
        bounds = [r for r in trace if "t0" in r]
        if not until<=bounds[0]["t0"]<bounds[-1]["t3"]:
            raise ValueError("Overlapping or unbracketed observation")
        until = bounds[-1]["t3"]
        if until<=times[-1][0]:
            section = dict(kind="unchanged",**runtime.summarize(trace,times))
        else:
            # The existing reader correctly rejects changed counters. Keep this
            # separate, failed probe with its original counter delta and exit.
            before,after = trace[0],trace[-1]
            delta = {k:n-before["throttle"][k] for k,n in after["throttle"].items()
                     if n!=before["throttle"][k]}
            if (delta!={"20":1} or before["cores"]["10"]!=before["cores"]["11"]
                    or before["cores"]["10"]!=20 or not 0<after["cpu_pct"]<=1.2
                    or abs(after["elapsed_s"]-before["seconds"])>1.
                    or not bounds[0]["t0"]<times[-1][0]<until):
                raise ValueError("Unexpected observer or throttle change")
            linked = []
            for stamp,t,_ in times:
                if t>=runtime.ALERT and bounds[0]["t0"]<=stamp<until:
                    linked.append(dict(peak_C=t,**inspect_interval(trace,rows,stamp)))
            section = dict(kind="throttle_change",delta=delta,probe_cpu_pct=after["cpu_pct"],
                           seconds=after["elapsed_s"],samples=after["samples"],covered_highs=linked,
                           guard_end=inspect_interval(trace,rows,times[-1][0]))
        sections.append(dict(**section,trace_sha256=sha(stream),lane=activity(trace),
                             supervised_lane=activity(trace,until=times[-1][0])))
    return dict(batch="cxthermal17",cell=cell,guard_sha256=sha(raw),observations=sections,
                supervised=run,**data)


if __name__=="__main__":
    mode,guard,*names = sys.argv[1:]
    if mode=="report":
        cool.MODULES += ("cx.heat_work",)
        sys.argv[1:] = ["--light","cx.heat_work","read",guard,*names]
        cool.main()
    elif mode=="read":
        print(json.dumps(report(guard,names),indent=2,allow_nan=False,sort_keys=True))
    else:
        raise ValueError("Use report with the completed guard and local observations")
