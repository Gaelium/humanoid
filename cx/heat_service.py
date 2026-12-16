"""Cross-check low-priority CPU time around the automatic service interval on 16 Dec."""
import argparse
from collections import Counter
from datetime import datetime
from hashlib import sha256
import json
import re

from .heat_link import guard
from .heat_probe import OUT

START = "2026-12-16T12:46:24.607+00:00"
END = "2026-12-16T12:48:30.067+00:00"
CPU_NS = 117486640000
T0,T1 = [datetime.fromisoformat(v).timestamp() for v in (START,END)]


def section(rows,lo,hi,hz):
    matched = [r for r in rows if lo<=r["t0"] and r["t3"]<=hi]
    stats = Counter()
    for r in matched:
        stats["covered"] += r["t2"]-r["t0"]
        for lane,parts in r["lanes"].items():
            user,nice,system,irq = parts
            stats["nice"] += nice
            stats["nice_"+lane] += nice
            if lane in ("10","11"):
                stats["user"] += user
                stats["system"] += system
                stats["irq"] += irq
        stats["editor"] += sum(n for k,p,n in r["ticks"] if k=="code")
    return dict(intervals=len(matched),covered_s=round(stats["covered"],4),
                nice_s=stats["nice"]/hz,editor_group_s=stats["editor"]/hz,
                nice_by_cpu_s={k:stats["nice_"+k]/hz for k in ("6","7","8","9","10","11","28")},
                core20_s={k:stats[k]/hz for k in ("user","system","irq")},
                core20_nice_s=(stats["nice_10"]+stats["nice_11"])/hz)


def assess(head,rows,entries):
    if (any(head["cores"][k]!=core for k,core in (("10",20),("11",20),("28",44)))
            or head["hz"]<=0 or not entries or not rows
            or any(a["t2"]>b["t0"] for a,b in zip(rows,rows[1:]))
            or any(not r["t0"]<=r["t1"]<r["t2"]<=r["t3"] for r in rows)):
        raise ValueError("Invalid coverage, CPU clock or topology")
    prior = [r for r in entries if r[0]<T0]
    overlap = [r for r in entries if T0<=r[0]<=T1]
    if (not prior or not overlap or entries[-1]!=overlap[-1]
            or prior[-1][2]!="rest" or any(r[2]!="rest" for r in overlap)):
        raise ValueError("Unverified rest interval")
    width = T1-T0
    windows = {label:section(rows,a,b,head["hz"]) for label,a,b in
               (("before",T0-width,T0),("service",T0,T1),("after",T1,T1+width),
                ("during_guard",T0,entries[-1][0]))}
    if any(windows[k]["covered_s"]<.95*width for k in ("before","service","after")):
        raise ValueError("Incomplete matched service windows")
    return dict(service="apt-daily-upgrade",start=START,end=END,elapsed_s=round(width,3),
                service_cpu_s=CPU_NS/1e9,ticks_per_s=head["hz"],windows=windows,
                guard=dict(prior_rest_ms=round(1000*(T0-prior[-1][0]),2),n=len(overlap),
                           last_s=round(overlap[-1][0]-T0,4),peak_C=max(t for _,t,_ in overlap),
                           ge85=sum(t>=85 for _,t,_ in overlap),ge90=sum(t>=90 for _,t,_ in overlap)))


def compare(trace,job):
    bound = T1+(T1-T0)
    rows = []
    digest = sha256()
    with trace.open("rb") as file:
        raw = file.readline()
        digest.update(raw)
        head = json.loads(raw)
        for raw in file:
            digest.update(raw)
            r = json.loads(raw)
            if "t0" not in r:
                continue
            if r["t0"]>bound:
                break
            if r["t3"]>=T0-(T1-T0):
                rows.append(r)
        else:
            raise ValueError("Need the post-service reference interval")
    return dict(**assess(head,rows,guard(job)),runtime_prefix_sha256=digest.hexdigest(),
                guard_sha256=sha256(job.read_bytes()).hexdigest())


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace")
    parser.add_argument("log")
    args = parser.parse_args()
    trace = OUT/"runtime"/args.trace
    job = OUT.parent/"thermals"/args.log
    if (not re.fullmatch(r"[0-9a-f]{32}\.jsonl",args.trace) or trace.resolve()!=trace
            or not re.fullmatch(r"cxsense\.drive_study-[0-9a-f]{32}\.csv",args.log)
            or job.resolve()!=job):
        parser.error("Expected private runtime and drive study basenames")
    print(json.dumps(compare(trace,job),sort_keys=True,indent=2,allow_nan=False))
