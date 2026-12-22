"""Read sealed clocks once. No worker launches, authorizations or changes to the guard."""
from bisect import bisect_left
import json
import os
from pathlib import Path
import sys

from . import epoch_lease, isolated_join, isolated_read, thermal_epoch, twin
from .co_report import read
from .co_run import require
from .reference import ROOT,sha

INITIAL = ["stem","wrist",*[f"view{i}" for i in range(1,8)],"gpuplace","watch0"]
ALL = [*INITIAL,*[f"watch{i}" for i in range(1,13)],*[f"crossview{i}" for i in range(4)],
       *[f"crosswatch{i}" for i in (0,1,9,10)]]


def window(rows,times,stop_utc,limit,seconds=60.):
    """Test the actual earlier window, with a full final idle minute, on one uninterrupted clock."""
    j = bisect_left([r["utc"] for r in rows],stop_utc+seconds,hi=limit)
    if j >= limit or rows[j]["t"]-times[0] < 300.:
        return None
    t = times[j]
    w = [thermal_epoch.weighted_window(rows,times,t-k*60.,t-(k-1)*60.) for k in range(5,0,-1)]
    ready = all(max(r["worker"],r["package"]) <= 65 for r in rows[j-2:j+1])
    return dict(after_s=rows[j]["utc"]-stop_utc,measured_eligible=ready and w[-1]["run_s"] == 0.
                and all(thermal_epoch.quiet_minute(a) for a in w),
                max_p95=max(a["p95_C"] for a in w),lane_peak=max(a["worker_C"] for a in w),
                package_peak=max(a["peak_C"] for a in w),other=max(a["other"] for a in w),
                idle_run_s=w[-1]["run_s"],ready=ready)


def session(path, prefix=()):
    meta = read(path/"start.json")
    m = json.loads(meta)
    b = m["binding"]
    require(m["mode"] == "isolated" and m["names"])
    if prefix:
        require(not (path/"end.json").exists() and 0 < len(prefix) <= len(m["names"]))
        last = json.loads(read(twin.BASE/prefix[-1]/"end.json"))
        seal,stop,jobs = last["clock"],last["stop"],prefix
    else:
        e = json.loads(read(path/"end.json"))
        seal,stop,jobs = e["clock"],e["stop"],e["completed"]
        require(len(m["names"]) == len(jobs) and not (path/"stopped.json").exists())
    raw = isolated_read.clock_prefix(path/"clock.csv",seal)
    require(bool(prefix) or len(raw) == (path/"clock.csv").stat().st_size)
    rows = isolated_read.decode(raw)
    times = [r["t"] for r in rows]
    previous = b["utc"]
    out = []
    for k,(name,job) in enumerate(zip(m["names"][:len(jobs)],jobs,strict=True)):
        folder = twin.BASE/job
        begin,last = [json.loads(read(folder/(p+".json"))) for p in ("start","end")]
        require(begin["session_sha256"] == sha(meta) and begin["session"] == path.name
                and begin["name"] == name[0] == job.split("-")[0] and begin["schedule"] == "cxthermal22"
                and last["status"] == 0 and set(last["files"]) == isolated_read.SEALED)
        for f,sig in last["files"].items():
            require(sha(read(folder/f)) == sig)
        for seal in (begin["prefix"],last["clock"]):
            prefix = raw[:seal["bytes"]]
            require(prefix.count(b"\n") == seal["samples"] and sha(prefix) == seal["sha256"])
        data = json.loads(read(folder/"result.json"))
        lo,hi = begin["prefix"]["samples"],last["clock"]["samples"]
        admit = epoch_lease.recent(rows[:lo],times[lo-1])
        start,stop = begin["start"],last["stop"]
        require(admit == begin["admission"] and all(a["run_s"] == 0. for a in admit)
                and start-previous >= 300. and 0 < data["cpu_s"] <= data["wall_s"] <= stop-start
                and rows[lo-1]["utc"] <= start <= rows[lo]["utc"] and 0 <= stop-rows[hi-1]["utc"] <= 1.)
        span = thermal_epoch.weighted_window(rows,times,times[lo-1],times[hi-1])
        require(0. < span["run_s"] < stop-start)
        potential = window(rows,times,previous,lo) if k else None
        out.append(dict(name=name[0],entry_s=start-previous,worker_s=stop-start,cpu_s=data["cpu_s"],
                        active=span,first=k == 0,earlier=potential,hash=last["files"]["result.json"]))
        previous = stop
    require(0 <= stop-previous < 2.)
    return dict(group=m["group"],key=path.name,clock=seal["sha256"],rows=out,tail_s=stop-previous,
                partial=bool(prefix))


def costs(runs):
    cases = [r for x in runs for r in x["rows"]]
    tested = [r for r in cases if r["earlier"] is not None]
    eligible = [r for r in tested if r["earlier"]["measured_eligible"]]
    entry,work,cpu = [sum(r[k] for r in cases) for k in ("entry_s","worker_s","cpu_s")]
    active = sum(r["active"]["run_s"] for r in cases)
    wait = sum(r["entry_s"]-r["earlier"]["after_s"] for r in eligible)
    require(0 <= wait <= entry and 0 < active < work and 0 < cpu <= work)
    return dict(groups=len(runs),actions=len(cases),entry_s=entry,worker_s=work,cpu_s=cpu,
                supervised_s=entry+work+sum(x["tail_s"] for x in runs),unsuspended_s=active,
                initial_s=sum(r["entry_s"] for r in cases if r["first"]),tested=len(tested),
                eligible=len(eligible),rejected=[r["name"] for r in tested if r not in eligible],
                earlier_opportunity_s=wait,model_1_to_5_s=2.*cpu,model_1_to_3_s=4.*cpu,
                package_peak_C=max(r["active"]["peak_C"] for r in cases),
                lane_peak_C=max(r["active"]["worker_C"] for r in cases),
                max_request_p95_C=max(r["active"]["p95_C"] for r in cases))


def observed(group):
    """Preserve separate session boundaries. A sealed action never credits an unsealed tail."""
    ordered = [n for n,_ in isolated_join.requested(group)]
    by_clock = {}
    for name in ordered:
        end, = twin.BASE.glob(name+"-*/end.json")
        key = json.loads(read(end.parent/"start.json"))["session"]
        require(key.startswith("series-") and Path(key).name == key)
        by_clock.setdefault(key,[]).append(end.parent.name)
    runs = []
    for key,jobs in by_clock.items():
        path = thermal_epoch.BASE/key
        complete = (path/"end.json").exists()
        runs.append(session(path,() if complete else jobs))
    require(runs and all(x["group"] == group for x in runs)
            and [a["name"] for x in runs for a in x["rows"]] == ordered)
    return runs


def report(which):
    names = INITIAL if which == "first" else ALL
    runs = [r for name in names for r in observed(name)]
    return dict(scope=which,applied=False,series=runs,all=costs(runs),
                g8=costs([r for r in runs if r["group"] in INITIAL[:9]]),
                g9=costs([r for r in runs if r["group"].startswith("watch")]),
                source=sha(read(ROOT/"cx/schedule_audit.py")))


if __name__ == "__main__":
    from . import cool
    args = sys.argv[1:]
    require(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15
            and os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.prefix) == ROOT/".venv"
            and args[-1] in ("first","all"))
    if len(args) == 1:
        cool.MODULES += ("cx.schedule_audit",)
        sys.argv[1:] = ["--light","cx.schedule_audit","read",*args]
        cool.main()
    else:
        require(args == ["read",args[-1]])
        print(json.dumps(report(args[-1]),sort_keys=True,allow_nan=False))
