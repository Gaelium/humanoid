"""Locate fast supervisor peaks inside slower process intervals without exposing IDs."""
import argparse
from bisect import bisect_right
from collections import Counter
import csv
from datetime import datetime
from hashlib import sha256
import json
import re

from .heat_cohort import intervals
from .heat_report import load, OUT


def guard(path):
    with path.open() as stream:
        log = csv.DictReader(stream)
        key = "sample_C" if "sample_C" in log.fieldnames else "cpu"
        return [(datetime.fromisoformat(r["utc"]).timestamp(), float(r[key]), r["state"]) for r in log]


def link(records, entries):
    times = [s for s, _, _ in entries]
    if (len(times) < 2 or any(t <= s for s,t in zip(times, times[1:]))
            or any(not 0. < temp <= 130. or state not in ("run","rest","abort")
                   for _,temp,state in entries)):
        raise ValueError("Bad guard trace")
    header, end = records[0], records[-1]
    tickrate = header["ticks"]
    topo = header["cores"]
    # Compare with the previously implicated editor, selected here only by
    # cumulative work. Count intervals with no usable counters as uncovered.
    observed = list(intervals(records))
    work = Counter()
    for _, _, values in observed:
        work.update({k:v for k,v in values.items() if k[0]=="code"})
    if not work or max(work.values()) == 0:
        raise ValueError("No editor counters")
    target = work.most_common(1)[0][0]
    covered, busy, spikes = 0, 0, 0
    events = []
    seen = set()
    for row, dt, groups in observed:
        t = row["t"]
        first = bisect_right(times,t-dt)
        past = bisect_right(times,t)
        if not first or t>times[-1] or target not in groups:
            continue
        covered += 1
        burst = groups[target] >= .20*tickrate
        busy += int(burst)
        # One event per hot observation interval. Keep all hot sample counts.
        hot = [i for i in range(first,past) if entries[i][1] >= 85]
        if not hot:
            continue
        if seen.intersection(hot):
            raise ValueError("Guard sample counted twice")
        seen.update(hot)
        i = max(hot, key=lambda j:entries[j][1])
        main = [(key,n) for key,n in groups.items() if n]
        leading = sorted(main, key=lambda kv:-kv[1])[:4]
        active = sorted(((n,int(k)) for k,n in row["active"].items()), reverse=True)
        threads = [dict(label=label,editor=(label,pid)==target,leader=pid==tid,
                        last_lane=lane,core=topo[str(lane)],moved=bool(moved),ticks=n)
                   for label,pid,tid,lane,n,moved in row["tasks"] if n>=2]
        events.append(dict(guard_peak_C=entries[i][1], hot_samples=len(hot),
                           state_before=entries[i-1][2], action=entries[i][2],
                           duration_ms=round(1000*dt,2), probe_C=row["p"], burst=burst,
                           editor_ticks=groups[target], worker_ticks=row["active"].get("28",0),
                           busiest=[dict(lane=k,core=topo[str(k)],ticks=n,
                                         **(dict(zip(("user","nice","system","irq"),
                                                     row["components"][str(k)],strict=True))
                                            if "components" in row else {}))
                                    for n,k in active if n==active[0][0]],
                           leading=[dict(label=key[0],ticks=n) for key,n in leading],
                           threads=threads))
        spikes += int(burst)
    if not covered:
        raise ValueError("No interval overlap")
    return dict(samples=end["samples"], ticks_per_s=tickrate,
                observer_cpu_pct=end["cpu_pct"], observer_peak_C=end["peak"],
                guard_peak_C=max(temp for _,temp,_ in entries),
                guard_hot=sum(t>=85 for _,t,_ in entries), linked_hot=len(seen),
                burst_intervals=busy, other_intervals=covered-busy,
                hot_during_burst=spikes, hot_other=len(events)-spikes, events=events)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("observer")
    cli.add_argument("guard")
    cli.add_argument("--native", action="store_true")
    args = cli.parse_args()
    directory = OUT.parent/("thermals" if args.native else "device")
    o, g = OUT/args.observer, directory/args.guard
    if (not re.fullmatch(r"[0-9a-f]{32}\.jsonl",o.name)
            or not re.fullmatch(r"[a-z0-9_.-]+-[0-9a-f]{32}\.csv",g.name)
            or o.parent!=OUT or g.parent!=directory or o.resolve()!=o or g.resolve()!=g):
        cli.error("Use completed project trace basenames")
    data = link(load(o), guard(g))
    data.update(trace_sha256=sha256(o.read_bytes()).hexdigest(),
                guard_sha256=sha256(g.read_bytes()).hexdigest())
    print(json.dumps(data, allow_nan=False, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
