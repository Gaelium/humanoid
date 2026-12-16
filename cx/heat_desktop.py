"""Relate a complete short process census to worker guard state without exporting PIDs."""
from collections import Counter
from hashlib import sha256
from statistics import median
import json
import re
import sys

from .heat_focus_report import read
from .heat_link import guard
from .heat_probe import OUT


def assess(records,entries):
    head,tail = records[0],records[-1]
    rows = records[1:-1]
    if (not rows or not 0<tail["cpu_pct"]<=1.2 or tail["throttle_delta"]
            or tail["samples"]!=len(rows) or not entries or
            entries[0][0]>rows[0]["t"] or entries[-1][0]<rows[-1]["t"]
            or any(b[0]<=a[0] for a,b in zip(entries,entries[1:]))):
        raise ValueError("Inconsistent observation")
    high = []
    resting_since = None
    for t,p,state in entries:
        if t>rows[-1]["t"]:
            break
        if state=="abort":
            raise ValueError("Aborted worker")
        if t>=rows[0]["t"] and p>=85:
            high.append((t,resting_since is not None and t-resting_since>=2.))
        if state=="run":
            resting_since = None
        elif state=="rest" and resting_since is None:
            resting_since = t
    scans = []
    for r in rows:
        if "sweep" not in r:
            continue
        _,a,b,_ = r["sweep"]
        lanes = Counter()
        for v in rows:
            if a<v["t"]<b:
                lanes.update({k:sum(ticks) for k,ticks in v["lanes"].items()})
        busy,count = lanes.most_common(1)[0]
        leading = r["groups"][0]
        scans.append(dict(seconds=round(b-a,4),peak_C=max(v["temp"] for v in rows if a<v["t"]<b),
            guard_peak_C=max((temp for t,temp,state in entries if a<t<b),default=None),
            leader=leading[0],leader_ticks=leading[2],leader_moved=leading[4],cpu=int(busy),
            core=head["cores"][busy],cpu_ticks=count,
            desktop=sum(n for name,_,n,*_ in r["groups"] if name in ("gnome-shell","Xorg")),
            low_priority_worker=sum(n for name,_,n,cpu,_,nice in r["groups"]
                                    if name.startswith("python") and cpu==28 and nice==15)))
    def summary(part):
        return dict(n=len(part),leaders=Counter(r["leader"] for r in part),
                    busiest=Counter(r["cpu"] for r in part),
                    leader_moved=sum(r["leader_moved"] for r in part),
                    median_leader_ticks=median(r["leader_ticks"] for r in part) if part else None)
    return dict(observer_cpu_pct=tail["cpu_pct"],seconds=tail["elapsed_s"],hz=head["ticks"],
                samples=len(rows),peak_C=tail["peak_C"],guard_highs=len(high),
                resting_highs=sum(v for t,v in high),windows=scans,all=summary(scans),
                warm=summary([r for r in scans if (r["guard_peak_C"] or 0)>=76]))


if __name__=="__main__":
    census,basename = sys.argv[1:]
    data,digest = read("census",census)
    path = OUT.parent/"thermals"/basename
    if not re.fullmatch("cxsense[.]relief_study-[a-f0-9]{32}[.]csv",basename) or path.resolve()!=path:
        raise ValueError("Unexpected comparison")
    print(json.dumps(dict(report=assess(data,guard(path)),census_sha256=digest,
                          guard_sha256=sha256(path.read_bytes()).hexdigest()),indent=2,sort_keys=True))
