"""Contrast host bursts with similar cooler intervals. Exports contain no process IDs."""
import argparse
from bisect import bisect_right
from collections import Counter
import csv
from datetime import datetime
import hashlib
import json
import re
from statistics import median

from .heat_probe import LABELS, OUT
from .heat_report import load, report


class States:
    """GPU logs record samples. Native CPU logs record transitions and five-second heartbeats."""

    def __init__(self, entries, heartbeat):
        self.t = [r[0] for r in entries]
        self.states = [r[1] for r in entries]
        self.heartbeat = heartbeat
        if not self.t or self.t != sorted(self.t) or heartbeat not in (.16, 5.2):
            raise ValueError("Missing or unordered guard states")

    def at(self, t):
        i = bisect_right(self.t, t)-1
        if i < 0 or t > self.t[-1] or t-self.t[i] > self.heartbeat:
            return "outside"
        return self.states[i]

    @classmethod
    def read(cls, path):
        with path.open() as f:
            rows = csv.DictReader(f)
            heartbeat = 5.2 if "sample_C" in rows.fieldnames else .16
            entries = [(datetime.fromisoformat(r["utc"]).timestamp(),r["state"]) for r in rows]
        return cls(entries,heartbeat)


def counts(row, grouped):
    """Process totals include all threads. Never add the separately sampled thread series."""
    if grouped:
        return {(name,pid):n for name,pid,n in row["groups"]}
    c = Counter()
    for name,pid,_,_,used,_ in row["tasks"]:
        c[name,pid] += used
    return c


def summarize(records, states, lane=28):
    raw = report(records,states)
    rows = [r for r in records if "t" in r]
    thermal = [(r["t"],r["sensors"]) for r in rows if "sensors" in r]
    if not raw["complete"] or raw["throttle_changes"] or not thermal:
        raise ValueError("Check incomplete coverage or changed throttle counts separately")
    topology = records[0]["cores"]
    grouped = "groups" in rows[0]
    if any(("groups" in r)!=grouped for r in rows):
        raise ValueError("Mixed counter sources")
    worker = str(lane)
    # Match on initial guard state and recorded worker CPU load. Do not match
    # on total or editor activity. Keep a 1 s buffer around every hot reading.
    epochs = []
    then = records[0]["utc"]
    for r in rows:
        t = r["t"]
        dt = t-then
        state = states.at(then)
        then = t
        c = counts(r,grouped)
        if any(k[0] not in LABELS|{"other"} or n < 0 for k,n in c.items()):
            raise ValueError("Unexpected counter label or value")
        epochs.append((t,dt,state,r["active"].get(worker,0),c))
    hot = [i for i,r in enumerate(rows) if r["p"]>=85]
    peaks = []
    for i in hot:
        if not peaks or rows[i]["t"]-rows[peaks[-1][-1]]["t"]>.5:
            peaks.append([])
        peaks[-1].append(i)
    candidates = [i for i,r in enumerate(rows) if r["p"]<76
                  and all(abs(r["t"]-rows[k]["t"])>1. for k in hot)]
    used, result = set(), []
    for indices in peaks:
        i = max(indices,key=lambda k:rows[k]["p"])
        r = rows[i]
        t,dt,state,busy,values = epochs[i]
        item = dict(offset_s=round(t-records[0]["utc"],3),peak_C=r["p"],n=len(indices),start=state,
                    end=states.at(t),worker_ticks=busy,total_ticks=sum(r["active"].values()),
                    active={k:n for k,n in r["active"].items() if n>=2})
        sample_t, sample = min(thermal,key=lambda k:abs(k[0]-t))
        if abs(sample_t-t)<=.12:
            item.update(sensor_offset_ms=round(1000*(sample_t-t),2),
                        measured_core_C={k:n for k,n in sample.items() if n>=80 or k==str(topology[worker])})
        item["stationary"] = sorted([name,cpu,topology[str(cpu)],ticks] for name,_,_,cpu,ticks,moved
                                    in r["tasks"] if not moved and ticks>=2 and name in LABELS
                                    and ticks<=r["active"].get(str(cpu),0)+2)
        result.append(item)
        if state not in ("run","rest") or not .05<=dt<=.26 or grouped and not values:
            continue
        options = []
        for j in candidates:
            s,gap,st,load,other = epochs[j]
            if (j in used or abs(t-s)>30 or st!=state or abs(dt-gap)>.012 or abs(load-busy)>1
                    or grouped and set(other)!=set(values)):
                continue
            options.append((abs(load-busy),abs(t-s),j))
        if not options:
            continue
        j = min(options)[-1]
        used.add(j)
        control = rows[j]
        other = epochs[j][-1]
        labels = sorted({key[0] for key in {*values,*other}})
        def total(v,name):
            return sum(n for (label,_),n in v.items() if name==label)
        item.update(reference_offset_s=round(control["t"]-t,3),reference_C=control["p"],
                    reference_worker_ticks=epochs[j][3],reference_total_ticks=sum(control["active"].values()),
                    activity={k:[total(values,k),total(other,k)] for k in labels})
    pairs = [p for p in result if "activity" in p]
    labels = sorted({key for pair in pairs for key in pair["activity"]})
    def deltas(name):
        diffs = [a-b for p in pairs if name in p["activity"] for a,b in [p["activity"][name]]]
        return dict(n=len(diffs),higher=sum(d>0 for d in diffs),lower=sum(d<0 for d in diffs),
                    median_ticks=median(diffs))
    return dict(summary={k:v for k,v in raw.items() if k!="episodes"},worker=lane,
                worker_core=topology[worker],ticks_per_s=records[0]["ticks"],matched=len(pairs),
                source="whole processes" if grouped else "watched threads",
                excess={k:deltas(k) for k in labels},episodes=result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace")
    parser.add_argument("guard")
    parser.add_argument("--native",action="store_true")
    args = parser.parse_args()
    if (not re.fullmatch("[0-9a-f]{32}[.]jsonl",args.trace) or
            not re.fullmatch("[a-z0-9.-]+-[0-9a-f]{32}[.]csv",args.guard)):
        parser.error("Specify one completed local trace and guard by basename")
    f = OUT/args.trace
    g = OUT.parent/("thermals" if args.native else "device")/args.guard
    if f.resolve()!=f or g.resolve()!=g:
        parser.error("Unexpected redirected input")
    def digests():
        return {k:hashlib.sha256(path.read_bytes()).hexdigest()
                for k,path in (("trace_sha256",f),("guard_sha256",g))}
    before = digests()
    evidence = summarize(load(f), States.read(g))
    if before != digests():
        parser.error("Wait for the probe and guard logs to close")
    evidence.update(before)
    print(json.dumps(evidence,indent=2,sort_keys=True,allow_nan=False))


if __name__=="__main__":
    main()
