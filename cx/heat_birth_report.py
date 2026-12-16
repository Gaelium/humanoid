"""Bind one burst of short-lived browser threads to temperatures and guard states."""
import argparse
from collections import Counter
from hashlib import sha256
import json
import re
from statistics import median

from .heat_focus_report import read, TARGET
from .heat_link import guard
from .heat_probe import OUT
from .quiet import PERIOD_S


def held(entries,t):
    """State transitions are logged as they happen. Require both boundary witnesses."""
    if (not entries or entries[0][0]>t-2 or entries[-1][0]<t+2 or
            any(b[0]<=a[0] for a,b in zip(entries,entries[1:]))):
        raise ValueError("Guard does not span pulse")
    before = [e for e in entries if e[0]<=t-2]
    during = [e for e in entries if t-2<e[0]<=t+2]
    if any(s=="abort" for _,_,s in before+during):
        raise ValueError("Aborted guard")
    rest = all(s=="rest" for _,_,s in before[-1:]+during)
    start = max((x for x,_,s in before if s=="run"),default=None)
    stopped = next((x for x,_,s in before if s=="rest" and (start is None or x>start)),None)
    return dict(rest=rest,prior_rest_lead_s=round(t-stopped,3) if rest else None,
                logged_peak_C=max((p for _,p,_ in during),default=None))


def profile(records):
    h,end = records[0],records[-1]
    rows = records[1:-1]
    t = h["target"]
    if (len(rows)!=end["samples"] or len(rows)<100 or end["changes"] or
            not 0<end["cpu_pct"]<=1.2 or end["peak_C"]!=max(r["p"] for r in rows)
            or rows[0]["t"]>t-6 or rows[-1]["t"]<t+6
            or any(a["ticks"]>b["ticks"] or not a["t"]<=a["end"]<b["t"]
                   or b["t"]-a["t"]>(.12 if abs(a["t"]-t)<1.1 else .55)
                   for a,b in zip(rows,rows[1:]))):
        raise ValueError("Missing intervals or unsafe observation")
    left,right = [min(range(len(rows)),key=lambda i:abs(rows[i]["end"]-t-x)) for x in (-.5,.5)]
    a,b = rows[left],rows[right]
    hz = h["hz"]
    group = (b["ticks"]-a["ticks"])*1000/hz
    lanes = Counter({k:n-a["lanes"][k] for k,n in b["lanes"].items()})
    primary,n = lanes.most_common(1)[0]
    top = Counter()
    confirmed = Counter()
    assigned = Counter()
    migrations = {}
    counts = Counter()
    for row in rows[left+1:right+1]:
        for index,ns,cpu,stable,moves in row["new"]:
            if ns<0 or str(cpu) not in lanes or moves<0:
                raise ValueError("Invalid scheduler data")
            top[index] += ns
            migrations[index] = moves
            if stable and ns:
                confirmed[index,cpu] += ns
                assigned[cpu] += ns
                counts[index,cpu] += 1
    strongest = max(confirmed,key=confirmed.get,default=None)
    support = 0 if strongest is None else confirmed[strongest]
    stable_samples = counts[strongest]
    hot = [r for r in rows if abs(r["t"]-t)<=2]
    outside = [r["p"] for r in rows if abs(r["t"]-t)>2]
    peak = max(hot,key=lambda r:r["p"])
    complete = end["unseen"]==0 and sum(top.values())<=1.e6*(group+1000/hz*2)
    return dict(seconds=end["seconds"],samples=len(rows),observer_cpu_pct=end["cpu_pct"],
                start_threads=h["initial"],created=end["created"],unread=end["unseen"],
                window_offsets_s=[round(r["end"]-t,4) for r in (a,b)],group_ms=group,
                new_ms=round(sum(top.values())/1e6,3),stable_ms=round(sum(assigned.values())/1e6,3),
                strongest_ms=round(support/1e6,3),strongest_intervals=stable_samples,
                strongest_cpu=None if strongest is None else strongest[1],
                busiest_cpu=int(primary),busiest_core=h["cores"][primary],busiest_total_ticks=n,hz=hz,
                leading_new=[dict(ms=round(ns/1e6,3),moves=migrations[i],
                                  stable=[dict(cpu=k,core=h["cores"][str(k)],ms=round(v/1e6,3))
                                          for (j,k),v in confirmed.most_common() if j==i])
                             for i,ns in top.most_common(4) if ns>0],
                peak_C=peak["p"],offset_s=round(peak["t"]-t,4),
                median_outside_C=median(outside),peak_outside_C=max(outside),
                accounting_usable=complete,
                group_burst=group>=150.,new_burst=complete and sum(top.values())>=100000000,
                stable_leader=complete and support>=100000000 and stable_samples>=2
                and strongest[1]==int(primary) and n>lanes.most_common(2)[1][1],
                high=peak["p"]>=85.)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("probe")
    cli.add_argument("log")
    args = cli.parse_args()
    records,digest = read("birth",args.probe)
    path = OUT.parent/"thermals"/args.log
    target = records[0]["target"]
    if (records[0]["pilot"] or abs(target-(TARGET+PERIOD_S))>1e-4 or
            not re.fullmatch("cxsense[.]relief_study-[a-f0-9]{32}[.]csv",args.log)
            or path.resolve()!=path):
        raise ValueError("Unregistered pulse or worker")
    stats = profile(records)
    state = held(guard(path),target)
    print(json.dumps(dict(target=target,profile=stats,guard=state,probe_sha256=digest,
                          guard_sha256=sha256(path.read_bytes()).hexdigest()),
                     sort_keys=True,indent=2,allow_nan=False))


if __name__=="__main__":
    main()
