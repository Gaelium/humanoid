"""Summarize one projected recurrence without exporting local identities."""
import argparse
from collections import Counter,defaultdict
from datetime import datetime
from hashlib import sha256
import json
import math
import re
from statistics import median

from .heat_probe import OUT

UTC = "2026-12-16T14:51:55.762+00:00"
TARGET = datetime.fromisoformat(UTC).timestamp()


def profile(head,rows,end,t=TARGET):
    if (end["samples"]!=len(rows) or end["throttle_delta"] or not 0<end["cpu_pct"]<=1.2
            or len(rows)<50 or rows[0]["t"]>t-8 or rows[-1]["t"]<t+8
            or any(not 0.<b["t"]-a["t"]<=.55 for a,b in zip(rows,rows[1:]))
            or max(r["p"] for r in rows)!=end["peak_C"]):
        raise ValueError("Incomplete or costly observation")
    bins = Counter()
    lanes = Counter()
    work = Counter()
    threads = defaultdict(list)
    for r in rows:
        k = math.floor(r["end"]-t+.5)
        bins[k] += r["ticks"]
        if k==0:
            lanes.update({int(i):sum(v) for i,v in r["lanes"].items()})
            for tid,i,moved,n in r["threads"]:
                work[tid] += n
                threads[tid].append((i,bool(moved)))
    count = bins.pop(0)
    others = max(bins.values())
    details = []
    for tid,total in work.most_common(5):
        history = threads[tid]
        details.append(dict(leader=tid==head["pid"],ms=round(total/1e6,3),
                            migrated=any(flag for i,flag in history),last_lanes=[i for i,flag in history],
                            last_cores=[head["cores"][str(i)] for i,flag in history]))
    inside = [r for r in rows if abs(r["t"]-t)<=2.]
    outside = [r["p"] for r in rows if abs(r["t"]-t)>2.]
    peak = max(inside,key=lambda r:r["p"])
    center = median(outside)
    return dict(target=UTC,seconds=end["elapsed_s"],observer_cpu_pct=end["cpu_pct"],
                samples=len(rows),threads_before=head["watched"],threads_after=rows[-1]["watched"],
                peak_inside_C=peak["p"],peak_offset_s=round(peak["t"]-t,4),
                median_outside_C=center,rise_C=peak["p"]-center,
                peak_outside_C=max(outside),equal_or_hotter=sum(v>=peak["p"] for v in outside),
                group_ticks=count,hz=head["ticks"],other_bin_max_ticks=others,
                other_bin_median_ticks=median(bins.values()),other_bins=len(bins),
                leading_threads=details,total_tracked_ms=round(sum(work.values())/1.e6,3),
                busiest=[dict(cpu=k,core=head["cores"][str(k)],ticks=n) for k,n in lanes.most_common(5)],
                periodic=count>=.15*head["ticks"] and count>others,
                high=peak["p"]>=85)


def census(rows,t=TARGET-1800.34):
    if rows[-1]["throttle_delta"] or not 0<rows[-1]["cpu_pct"]<=1.2:
        raise ValueError("Interrupted or costly census")
    scans = [r for r in rows if "sweep" in r]
    primary, = [r for r in scans if r["sweep"][1]<t<r["sweep"][2]]
    key, = [pid for name,pid,*_ in primary["groups"] if name=="firefox"]
    def ticks(sample):
        return sum(n for name,pid,n,*_ in sample["groups"] if name=="firefox" and pid==key)
    return dict(sweeps=len(scans),ticks=ticks(primary),median=median(map(ticks,scans)),
                other_max=max(ticks(r) for r in scans if r is not primary),
                seconds=rows[-1]["elapsed_s"],samples=rows[-1]["samples"],
                observer_cpu_pct=rows[-1]["cpu_pct"],peak_C=rows[-1]["peak_C"])


def read(kind,basename):
    path = OUT/kind/basename
    if not re.fullmatch("[a-f0-9]{32}[.]jsonl",basename) or path.resolve()!=path:
        raise ValueError("Use a local observer basename")
    raw = path.read_bytes()
    return [json.loads(s) for s in raw.splitlines()],sha256(raw).hexdigest()


if __name__=="__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("census")
    cli.add_argument("focus")
    args = cli.parse_args()
    a,h = read("census",args.census)
    b,g = read("focus",args.focus)
    print(json.dumps(dict(census=census(a),focus=profile(b[0],b[1:-1],b[-1]),
                          census_sha256=h,focus_sha256=g),indent=2,sort_keys=True,allow_nan=False))
