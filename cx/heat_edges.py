"""Cross-check observer-only peaks and events just across a guard time boundary."""
import argparse
from bisect import bisect_left
from collections import Counter
from hashlib import sha256
import json
import re

from .heat_cohort import intervals
from .heat_link import guard
from .heat_report import OUT, load


def check(records, rows):
    start, end = rows[0][0], rows[-1][0]
    times = [v[0] for v in rows]
    if any(b<=a for a,b in zip(times,times[1:])):
        raise ValueError("Expected ordered supervisor readings")
    window = [(r,dt,g) for r,dt,g in intervals(records) if start<=r["t"]-dt and r["t"]<=end]
    editors = Counter()
    for r,dt,groups in window:
        editors.update({k:n for k,n in groups.items() if k[0]=="code"})
    if not editors:
        raise ValueError("No overlap with the measured group")
    target = editors.most_common(1)[0][0]
    topology = records[0]["cores"]
    events = []
    for r,dt,groups in window:
        if r["p"]<85:
            continue
        t = r["t"]
        i = bisect_left(times,t)
        nearby = [dict(offset_ms=round((ts-t)*1000,3),package_C=temp,action=state)
                  for ts,temp,state in rows[max(0,i-1):i+1]]
        loads = sorted((n,int(k)) for k,n in r["active"].items())
        threads = [dict(last_cpu=last,core=topology[str(last)],ticks=n,
                        moved=bool(moved),leader=(p==tid))
                   for name,p,tid,last,n,moved in r["tasks"] if (name,p)==target]
        events.append(dict(elapsed_s=round(t-start,4),observer_C=r["p"],duration_ms=round(1000*dt,3),
                           surrounding=nearby,editor_ticks=groups.get(target),editor_threads=threads,
                           peaks=[dict(cpu=k,core=topology[str(k)],ticks=n,
                                       parts=r.get("components",{}).get(str(k)))
                                  for n,k in reversed(loads) if n==loads[-1][0]],
                           hottest_core_C=max(r.get("sensors",{}).values(),default=None)))
    return dict(covered=len(window),events=events,ticks_per_s=records[0]["ticks"],
                parts=["user","nice","system","interrupt"])


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("probe")
    p.add_argument("guard")
    p.add_argument("--native", action="store_true")
    args = p.parse_args()
    if (not re.fullmatch(r"[0-9a-f]{32}\.jsonl",args.probe)
            or not re.fullmatch(r"[a-z0-9_.-]+-[0-9a-f]{32}\.csv",args.guard)):
        p.error("Expected paired local basenames")
    trace = OUT/args.probe
    job = OUT.parent/("thermals" if args.native else "device")/args.guard
    if trace.resolve()!=trace or job.resolve()!=job:
        p.error("Redirected telemetry")
    data = check(load(trace),guard(job))
    data.update(trace_sha256=sha256(trace.read_bytes()).hexdigest(),
                guard_sha256=sha256(job.read_bytes()).hexdigest())
    print(json.dumps(data,indent=2,sort_keys=True,allow_nan=False))
