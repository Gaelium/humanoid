"""Relate bounded scheduler run times to readings from the independent guard."""
import argparse
from bisect import bisect_right
from collections import Counter
from hashlib import sha256
import json
import re
from statistics import median

from .heat_link import guard
from .heat_probe import OUT

ALERT = 85


def event(row,i,entries,topology,target):
    lanes = [(sum(v),int(k)) for k,v in row["lanes"].items()]
    groups = sorted(row["ticks"],key=lambda e:-e[2])
    peak = max((n for n,k in lanes),default=None)
    contributors = []
    for name,pid,tid,role,lane,moved,ns in sorted(row["used"],key=lambda e:-e[-1]):
        if ns<1.e6:
            break
        contributors.append(dict(process=name,editor=pid==target,role=role,ms=round(ns/1.e6,3),
                                 last_lane=lane,core=topology[str(lane)],migrated=bool(moved)))
    return dict(package_C=entries[i][1],action=entries[i][2],prior_state=entries[i-1][2],
                busiest=[dict(lane=k,core=topology[str(k)],ticks=n,split=row["lanes"][str(k)])
                         for n,k in sorted(lanes) if n==peak],
                leading_ticks=[dict(process=name,editor=pid==target,ticks=n)
                               for name,pid,n in groups[:4] if n],threads=contributors[:10])


def summarize(data,entries):
    head,end = data[0],data[-1]
    times = [t for t,temp,state in entries]
    if (head["schema"]!=1 or len(times)<2 or any(b<=a for a,b in zip(times,times[1:]))
            or any(not 0.<x<=130. or s not in ("run","rest","abort") for _,x,s in entries)
            or head["throttle"]!=end["throttle"] or not 0<end["cpu_pct"]<=1.2
            or abs(head["seconds"]-end["elapsed_s"])>1.):
        raise ValueError("Invalid host monitoring interval or counters")
    rows = [r for r in data[1:-1] if "t2" in r]
    resets = sum("refresh" in r for r in data[1:-1])
    if not rows or end["samples"]-len(rows)-resets not in (0,1):
        raise ValueError("Incomplete runtime evidence")
    hz = head["hz"]
    editor = Counter()
    for r in rows:
        editor.update({pid:n for name,pid,n in r["ticks"] if name=="code"})
    if not editor or not max(editor.values()):
        raise ValueError("No editor counters")
    target = editor.most_common(1)[0][0]
    prior = -1.
    spans,samples,hot,covered = [],set(),[],0
    ticks,roles,lanes,high = Counter(),Counter(),Counter(),Counter()
    warm,active = Counter(),Counter()
    bursts = []
    last = None
    for r in rows:
        a,b,c,d = [r["t"+str(i)] for i in range(4)]
        if not prior<=a<=b<c<=d or d-a>1.:
            raise ValueError("Clock discontinuity")
        prior = c
        if a<times[0] or d>times[-1]:
            continue
        # Values read during the counter sweeps, or on either rounded
        # millisecond boundary, cannot be cleanly placed inside this interval.
        left = bisect_right(times,b+.001)
        right = bisect_right(times,c-.001)
        groups = {pid:n for name,pid,n in r["ticks"]}
        if target not in groups:
            continue
        covered += 1
        spans.append(c-a)
        burst = groups[target]>=.2*hz
        ticks[burst] += groups[target]
        if burst and (last is None or a-last>.5):
            bursts.append(a)
        if burst:
            last = a
        for name,pid,tid,role,lane,moved,ns in r["used"]:
            if pid==target and name=="code":
                roles[burst,role] += ns
                lanes[burst,lane] += ns
        if right<=left:
            continue
        i = max(range(left,right),key=lambda i:entries[i][1])
        label = "burst" if burst else "ordinary"
        high[label] += 1
        high[label+"_peak"] = max(high[label+"_peak"],entries[i][1])
        for threshold in (76,80):
            warm[label,threshold] += int(entries[i][1]>=threshold)
        if entries[i][1]>=76:
            for name,pid,tid,role,lane,moved,ns in r["used"]:
                if pid==target and name=="code":
                    active[label,lane] += ns
        elevated = [j for j in range(left,right) if entries[j][1]>=ALERT]
        if not elevated:
            continue
        if samples.intersection(elevated):
            raise ValueError("Repeated hot observation")
        samples.update(elevated)
        hot.append(dict(burst=burst,hot_samples=len(elevated),interval_ms=round((c-a)*1000,3),
                        editor_ticks=groups[target],**event(r,i,entries,head["cores"],target)))
    if not covered or not high["burst"]+high["ordinary"]:
        raise ValueError("No overlap with guard")
    def cohort(flag,label):
        roles_ms = {k:round(n/1.e6,2) for (v,k),n in roles.items() if v==flag}
        return dict(sampled_intervals=high[label],peak_C=high[label+"_peak"] or None,
                    ge76_intervals=warm[label,76],ge80_intervals=warm[label,80],
                    warm_editor_last_lanes=[
                        dict(cpu=k,core=head["cores"][str(k)],ms=round(n/1.e6,2))
                        for (v,k),n in sorted(active.items(),key=lambda e:-e[1]) if v==label][:5],
                    hot_intervals=sum(h["burst"]==flag for h in hot),
                    editor_total_ms=round(ticks[flag]*1000/hz,2),roles_ms=roles_ms,
                    leading_last_lanes=[dict(cpu=k,core=head["cores"][str(k)],ms=round(n/1.e6,2))
                                        for (v,k),n in sorted(lanes.items(),key=lambda e:-e[1])
                                        if v==flag][:5])
    gaps = [b-a for a,b in zip(bursts,bursts[1:])]
    observed = [t for ts,t,_ in entries if rows[0]["t0"]<=ts<=rows[-1]["t3"]]
    return dict(seconds=end["elapsed_s"],samples=end["samples"],probe_cpu_pct=end["cpu_pct"],
                measured_intervals=covered,median_ms=round(median(spans)*1000,3),ticks_per_s=hz,
                burst_episodes=len(bursts),median_gap_s=round(median(gaps),3) if gaps else None,
                burst=cohort(True,"burst"),ordinary=cohort(False,"ordinary"),
                peak_C=max(observed),hot_samples=sum(x>=ALERT for x in observed),linked=len(samples),
                events=hot,throttle_change=0,split=["user","nice","system","interrupt"])


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("trace")
    cli.add_argument("guard")
    cli.add_argument("--native",action="store_true")
    args = cli.parse_args()
    if (not re.fullmatch(r"[0-9a-f]{32}\.jsonl",args.trace)
            or not re.fullmatch(r"[a-z0-9_.-]+-[0-9a-f]{32}\.csv",args.guard)):
        cli.error("Expected private project basenames")
    trace = OUT/"runtime"/args.trace
    job = OUT.parent/("thermals" if args.native else "device")/args.guard
    if trace.resolve()!=trace or job.resolve()!=job:
        cli.error("Unexpected redirected files")
    raw = trace.read_bytes()
    result = summarize(list(map(json.loads,raw.splitlines())),guard(job))
    result.update(trace_sha256=sha256(raw).hexdigest(),guard_sha256=sha256(job.read_bytes()).hexdigest())
    print(json.dumps(result,sort_keys=True,indent=2,allow_nan=False))


if __name__=="__main__":
    main()
