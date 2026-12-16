"""Event and background rates for overlapping host process activity in bounded probes."""
import argparse
from collections import Counter
from hashlib import sha256
import json
import re
from statistics import median

from .heat_report import load, OUT
from .heat_probe import LABELS


def intervals(records):
    header = records[0]
    if "end" not in records[-1] or records[-1]["throttle"]!=header["throttle"]:
        raise ValueError("Check incomplete probes or thermal throttling separately")
    start = header["utc"]
    for r in records[1:-1]:
        t = r["t"]
        dt = t-start
        start = t
        if not (.05<=dt<=.26) or "groups" not in r or not r["groups"]:
            continue
        values = {(label,pid):ticks for label,pid,ticks in r["groups"]}
        if (len(values)!=len(r["groups"]) or len(values)>8
                or any(k[0] not in LABELS|{"other"} or n<0 for k,n in values.items())):
            raise ValueError("Bad process counts")
        yield r,dt,values


def cohort(traces):
    if not traces:
        raise ValueError("No probe windows")
    work = Counter()
    earlier = 0.
    for records in traces:
        if (records[0]["utc"]<earlier or records[0]["cores"]!=traces[0][0]["cores"]
                or records[0]["ticks"]!=traces[0][0]["ticks"]):
            raise ValueError("Overlapping or different hosts")
        earlier = records[-1]["end"]
        for _,_,values in intervals(records):
            work.update(values)
    if not work:
        raise ValueError("No observed process activity")
    # Descriptive post hoc check. The most CPU-active tracked process is selected
    # by total ticks in all traces, without filtering on temperature.
    top = work.most_common(1)[0][0]
    output = []
    for trace in traces:
        header = trace[0]
        hz = header["ticks"]
        topology = header["cores"]
        samples = [(r,dt,ticks[top]) for r,dt,ticks in intervals(trace) if top in ticks]
        heavy = [r for r,dt,n in samples if n>=2*hz*dt]
        event = []
        for row,dt,used in samples:
            if row["p"]<85:
                continue
            active = row["active"]
            busiest = sorted(int(k) for k,n in active.items() if n==max(active.values()))
            threads = [dict(last_lane=lane,physical_core=topology[str(lane)],
                            ticks=n,moved=bool(moved),leader=(pid==tid))
                       for name,pid,tid,lane,n,moved in row["tasks"]
                       if (name,pid)==top and n>=2]
            event.append(dict(peak_C=row["p"],group_ticks=used,seconds=round(dt,4),
                              equivalent_lanes=round(used/hz/dt,2),busiest=busiest,threads=threads))
        quiet = [r for r,dt,n in samples if n<2*hz*dt]
        def count(data):
            return dict(n=len(data),hot=sum(r["p"]>=85 for r in data),
                        cool=sum(r["p"]<76 for r in data),median_C=median(r["p"] for r in data) if data else None)
        output.append(dict(n=trace[-1]["samples"],total_hot=sum(r["p"]>=85 for r in trace[1:-1]),
                           coverage=len(samples),at_least_two_lanes=count(heavy),below_two_lanes=count(quiet),
                           events=event))
    return dict(label=top[0],ticks_per_s=traces[0][0]["ticks"],observations=output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("files",nargs="+")
    args = parser.parse_args()
    paths = [OUT/f for f in args.files]
    if any(not re.fullmatch("[0-9a-f]{32}[.]jsonl",p.name) or p.parent!=OUT or p.resolve()!=p for p in paths):
        parser.error("Use local trace basenames")
    result = cohort([load(p) for p in paths])
    for p,row in zip(paths,result["observations"],strict=True):
        row["trace_sha256"] = sha256(p.read_bytes()).hexdigest()
    print(json.dumps(result,indent=2,sort_keys=True,allow_nan=False))


if __name__=="__main__":
    main()
