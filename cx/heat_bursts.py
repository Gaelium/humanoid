"""Describe the cadence of editor bursts in a closed, local passive trace.

Use the largest tracked editor group by accumulated CPU ticks. Never emit
a PID, thread identifier, path, arguments, private clock or raw observation.
"""
import argparse
from collections import Counter
from hashlib import sha256
import json
import re
from statistics import median

from .heat_cohort import intervals
from .heat_report import load, OUT


def describe(trace):
    header, footer = trace[0], trace[-1]
    rows = list(intervals(trace))  # checks closure and core throttle counters
    totals = Counter()
    for _, _, groups in rows:
        totals.update({k: v for k, v in groups.items() if k[0] == "code"})
    if not totals or footer["samples"] != len(trace)-2:
        raise ValueError("Missing group or incomplete sample window")
    picked = totals.most_common(1)[0][0]
    samples = [(r, dt, group[picked]) for r,dt,group in rows if picked in group]
    hz = header["ticks"]
    cohort = []
    for r,dt,n in samples:
        if n < .20*hz:
            continue
        if not cohort or r["t"]-cohort[-1][-1]["t"] > .46:
            cohort.append([])
        cohort[-1].append(r)
    gaps = [y[0]["t"]-x[0]["t"] for x,y in zip(cohort,cohort[1:])]
    high = []
    for r,dt,n in samples:
        if r["p"] < min(85, footer["peak"]):
            continue
        busy = sorted(((ticks,int(c)) for c,ticks in r["active"].items()),reverse=True)
        main = [(last,count,bool(moved)) for group,pid,tid,last,count,moved in r["tasks"]
                if (group,pid)==picked and pid==tid]
        high.append(dict(package_C=r["p"], interval_ms=round(dt*1000,1), group_ticks=n,
                         busiest=[dict(logical=cpu,physical=header["cores"][str(cpu)],ticks=count)
                                  for count,cpu in busy[:4]], main=main))
    def count(threshold):
        hot = [n for r,_,n in samples if r["p"]>=threshold]
        return dict(total=sum(r["p"]>=threshold for r in trace[1:-1]),
                    tracked=len(hot), same_sample=sum(n>=.20*hz for n in hot))
    return dict(seconds=footer["seconds"], samples=footer["samples"],observer_cpu_pct=footer["cpu_pct"],
                covered=len(samples), group=picked[0], ticks_per_s=hz, bursts=len(cohort), gaps=len(gaps),
                median_gap_s=round(median(gaps),3) if gaps else None,
                gaps_5p5_through_6p6_s=sum(5.5<=d<=6.6 for d in gaps),
                min_sample_ms=round(1000*min(dt for _,dt,_ in samples),2),
                max_sample_ms=round(1000*max(dt for _,dt,_ in samples),2),
                package_peak_C=footer["peak"], above={k:count(k) for k in (67,76,85,94)},
                high_or_max_samples=high, throttle_changes=0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace")
    filename = parser.parse_args().trace
    path = OUT/filename
    if not re.fullmatch("[0-9a-f]{32}[.]jsonl",filename) or path.resolve()!=path:
        parser.error("Use a completed local profile basename")
    key = sha256(path.read_bytes()).hexdigest()
    result = describe(load(path))
    if key != sha256(path.read_bytes()).hexdigest():
        raise ValueError("Trace changed")
    print(json.dumps(dict(**result,trace_sha256=key),sort_keys=True,allow_nan=False,indent=2))


if __name__ == "__main__":
    main()
