"""Summarize local host heat and scheduler samples without disclosing process identifiers."""
import argparse
from bisect import bisect_right
from collections import Counter, defaultdict
import csv
from datetime import datetime
import json
from pathlib import Path
import re

from .heat_probe import OUT


def load(path):
    with path.open() as source:
        records = [json.loads(line) for line in source if line.endswith("\n")]
    if len(records) < 2 or "cores" not in records[0]:
        raise ValueError("Expected a probe header and samples")
    return records


class Window:
    """Time-align independent measurements without treating idle gaps as worker activity."""
    def __init__(self, rows):
        self.times = [r[0] for r in rows]
        self.labels = [r[1] for r in rows]
        if self.times != sorted(self.times):
            raise ValueError("Unordered guard timestamps")

    def at(self, t):
        i = bisect_right(self.times,t)-1
        return self.labels[i] if i >= 0 and t-self.times[i] <= .16 else "outside"


def guard(paths):
    rows = []
    for path in paths:
        with path.open() as stream:
            for r in csv.DictReader(stream):
                rows.append((datetime.fromisoformat(r["utc"]).timestamp(),r["state"]))
    return Window(sorted(rows))


def classify(prev, row, hz):
    """Require one unchanged thread to account for most of the busiest logical CPU."""
    dt = row["t"]-prev
    if dt <= 0 or dt > .3:
        return "gap", None, None
    busy = sorted(((ticks,int(c)) for c,ticks in row["active"].items()), reverse=True)
    if not busy or busy[0][0] < .6*dt*hz or len(busy)>1 and busy[0][0] == busy[1][0]:
        return "mixed", None, None
    ticks, cpu = busy[0]
    candidates = [(group,pid,tid) for group,pid,tid,last,used,moved in row["tasks"]
                  if not moved and last == cpu and .6*ticks <= used <= ticks+2 and used >= .5*dt*hz]
    if len(candidates) != 1:
        return "unassigned", cpu, None
    return candidates[0][0],cpu,candidates[0][1:]


def report(records, monitor, *, private=False):
    header = records[0]
    hz = header["ticks"]
    cores = {int(c):int(v) for c,v in header["cores"].items()}
    rows = [v for v in records[1:] if "t" in v]
    if not rows:
        raise ValueError("Empty probe")
    previous = header["utc"]
    totals, sensors, events = defaultdict(Counter), Counter(), []
    counters = header["throttle"]
    costs = {"complete":"end" in records[-1]}
    for row in rows:
        group, cpu, key = classify(previous,row,hz)
        previous = row["t"]
        if key and private:
            group += "-"+str(key[0])+"/"+str(key[1])
        if "throttle" in row:
            counters = row["throttle"]
        if "cost" in row:
            costs.update(observer_cpu_pct=round(row["cost"]*100/(row["t"]-header["utc"]),3),
                         last_interval_s=row["period"])
        for core,val in row.get("sensors",{}).items():
            sensors[core] = max(val,sensors[core])
        p = row["p"]
        section = "hot" if p >= 85 else "warm" if p >= 76 else "base"
        label = monitor.at(row["t"])
        totals[section][group] += 1
        totals[section+"_state"][label] += 1
        if section == "hot":
            totals["hot_cpu"][str(cpu)] += 1
            if not events or row["t"]-events[-1][-1][0] > .5:
                events.append([])
            events[-1].append((row["t"],p,group,cpu,label))
    if costs["complete"]:
        counters = records[-1]["throttle"]
        costs["observer_cpu_pct"] = records[-1]["cpu_pct"]
    throttle = {k:v-header["throttle"][k] for k,v in counters.items() if v!=header["throttle"][k]}
    bursts = []
    for episode in events:
        t,peak,name,cpu,label = max(episode,key=lambda x:x[1])
        bursts.append(dict(offset_s=round(t-header["utc"],3), peak=peak, group=name, logical=cpu,
                           core=cores.get(cpu), state=label, n=len(episode)))
    return dict(**costs, seconds=round(previous-header["utc"],3), n=len(rows),
                peak=max(r["p"] for r in rows), counts=dict(totals), bursts=len(events),
                peaks=Counter(e["group"] for e in bursts), critical=[e for e in bursts if e["peak"]>=94],
                core_peak=dict(sensors.most_common(6)), throttle_changes=throttle, episodes=bursts)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("trace")
    p.add_argument("--guard", nargs="*", default=[])
    p.add_argument("--private", action="store_true", help="Include local PIDs and thread IDs")
    p.add_argument("--compact", action="store_true")
    args = p.parse_args()
    if (not re.fullmatch(r"[0-9a-f]{32}\.jsonl",args.trace)
            or any(not re.fullmatch(r"[a-z0-9-]+\.csv",k) for k in args.guard)):
        p.error("Use local probe and device basenames")
    windows = guard([OUT.parent/"device"/f for f in args.guard])
    summary = report(load(OUT/args.trace),windows,private=args.private)
    if args.compact:
        summary.pop("episodes")
        for name in ("base","warm","base_state","warm_state"):
            summary["counts"].pop(name,None)
    print(json.dumps(summary, sort_keys=True, allow_nan=False))
