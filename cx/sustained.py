"""Count useful work and complete supervisor minutes without altering the guard."""
import csv
from datetime import datetime
from io import StringIO
import json
from math import ceil, isfinite
import re
from statistics import mean
import sys

from .reference import ROOT, sha

LOCAL = ROOT/".local"
OUTPUT = LOCAL/"cx01/jobs"
STORE = LOCAL/"cxjobs"
CPU = "cxrooms02"
CELLS = ("deep8","both8","stagger8","aim8")


def require(condition):
    if not condition:
        raise ValueError("Inconsistent production evidence")


def minutes(log,mode,initial,elapsed):
    """A return message follows a triggering minute, or precedes a possibly mixed one."""
    opened = False
    fallback = None
    rows = []
    transition = set()
    warm = False
    for s in log.splitlines():
        if s.startswith("Pacing "):
            require(not opened and s==f"Pacing {mode} {initial} qualified")
            opened = True
        elif s.startswith("Restore "):
            a,b,t,p,w = s.split()
            require(opened and fallback is None and b=="1:7" and float(t)>0 and
                    0<float(p)<94 and 0<float(w)<94)
            fallback = dict(after_complete_minutes=len(rows),package_C=float(p),worker_C=float(w))
            if not warm:
                # A partial minute may already have begun. Do not count it as a full fallback minute.
                transition.add(len(rows))
            warm = False
        elif s.startswith("Production minute "):
            _,_,ratio,content = s.split(" ",3)
            require(opened and not warm and int(ratio)==(7 if fallback else initial))
            r = json.loads(content)
            require(all(isfinite(v) for v in r.values()) and r["samples"]>=50 and
                    0<r["median_C"]<=r["p95_C"]<=r["peak_C"]<94 and 0<r["worker_C"]<94
                    and 0<=r["possible_work_highs"] and 0<=r["suspended_highs"]
                    and r["possible_work_highs"]+r["suspended_highs"]<=r["samples"])
            if mode=="cloth":
                require(0<r["GPU_C"]<85 and r["min_free"]>=1332)
            warm = fallback is None and (r["p95_C"]>70 or r["worker_C"]>=76 or
                                         r["possible_work_highs"]>0 or r["GPU_C"]>=74)
            rows.append(r)
    require(opened and not warm and initial in (1,2,3,5) and 0<elapsed and
            -.1<=elapsed-60*len(rows)<=62+2*len(rows))
    first = len(rows) if fallback is None else fallback["after_complete_minutes"]
    mixed = int(first in transition and first<len(rows))
    return dict(qualified_rest=initial,restore=fallback,minutes=len(rows),
                original_minutes=first,mixed_or_uncertain=mixed,
                fallback_minutes=len(rows)-first-mixed,
                samples=sum(r["samples"] for r in rows),
                max_p95_C=max((r["p95_C"] for r in rows),default=None),
                worker_peak_C=max((r["worker_C"] for r in rows),default=None),
                mean_other_cores=round(mean(r["other"] for r in rows),3) if rows else None,
                suspended_high_samples=sum(r["suspended_highs"] for r in rows),
                possible_work_high_samples=sum(r["possible_work_highs"] for r in rows))


def cpu_row(text):
    name, = re.findall(r"^CPU .* light True, log ([a-zA-Z0-9_.-]+\.csv)$",text,re.M)
    path = STORE/"thermals"/name
    require(path.resolve()==path)
    raw = path.read_bytes()
    readings = list(csv.DictReader(StringIO(raw.decode())))
    start = datetime.fromisoformat(readings[0]["utc"])
    (elapsed,rest,peak), = re.findall(r"^Elapsed ([.\d]+) s, suspended ([.\d]+) s, "
                                      r"peak CPU package ([.\d]+) C$",text,re.M)
    seconds = float(elapsed)
    require(all(r["state"] in ("run","rest","abort") for r in readings) and
            float(readings[-1]["elapsed_s"])<=seconds+.1)
    launches = []
    for p in (STORE/CPU/"launches").glob("*.json"):
        meta = json.loads(p.read_bytes())
        if 0<=(datetime.fromisoformat(meta["utc"])-start).total_seconds()<seconds:
            launches.append((p.stem,meta))
    (key,meta), = launches
    require(meta["workers"]==1 and meta["affinity"]==[28])
    completed = []
    for path in (STORE/CPU/"completed").glob("*.json"):
        rec = json.loads(path.read_bytes())
        if rec["execution"]==key:
            require(rec["job"]==path.stem and rec["job"] in meta["jobs"] and
                    0<=(datetime.fromisoformat(rec["finished"])-start).total_seconds()<=seconds+.1)
            completed.append(rec)
    return dict(launch=key,elapsed_s=seconds,rest_s=float(rest),cpu_peak_C=float(peak),
                recorded_action_cpu_s=round(sum(r["cpu_s"] for r in completed),3),
                saved=len(completed),telemetry_sha256=sha(raw))


def device_row(text,records):
    name, = re.findall(r"^Preflight \S+ ([a-z0-9-]+\.csv) ",text,re.M)
    path = STORE/"device"/name
    require(path.resolve()==path)
    raw = path.read_bytes()
    guard = sha(raw)
    row, = [r for r in records if r["telemetry_sha256"]==guard]
    extra = {}
    if not re.search(r"^Pacing ",text,re.M):
        extra["fixed_review"] = review_fixed(list(csv.DictReader(StringIO(raw.decode()))),
                                              int(row["worker_exit"]))
    return dict(**extra,launch=row["run"],elapsed_s=float(row["elapsed_s"]),rest_s=float(row["rest_s"]),
                cpu_peak_C=float(row["cpu_peak_C"]),saved=int(row["new_saved_exchanges"]),
                telemetry_sha256=guard,restored=int(row["restored_exchanges"]),
                worker_exit=int(row["worker_exit"]),gpu_peak_C=int(row["gpu_peak_C"]),
                peak_worker_MiB=int(row["worker_peak_MiB"]),min_free_MiB=int(row["min_free_MiB"]),
                activity_peak_pct=int(row["activity_peak_pct"]))


def review_fixed(rows,worker_exit):
    """Review an ordinary light launch after reconciliation, including the partial tail."""
    from .heat_work import phase
    phases = phase(rows,aborted=worker_exit!=0)["phases"]
    complete = int(float(rows[-1]["s"])//60)
    p95 = []
    buckets = [[] for _ in range(complete)]
    for r in rows:
        minute = int(float(r["s"])//60)
        if minute<complete:
            buckets[minute].append(float(r["cpu"]))
    for minute in buckets:
        require(len(minute)>=50)
        p95.append(sorted(minute)[ceil(.95*len(minute))-1])
    worker = max(float(r["core_worker"]) for r in rows)
    uncertain = sum((phases[k] or {}).get("high",0) for k in ("runnable","recent"))
    checks = dict(completed=worker_exit==0,duration=complete>=20,
                  no_unassigned_high=uncertain==0,worker=worker<76,
                  sustained=bool(p95) and max(p95)<=70,
                  package=max(float(r["cpu"]) for r in rows)<90,
                  device=max(float(r["temp"]) for r in rows)<74,
                  memory=min(int(r["free"]) for r in rows)>=2048)
    return dict(minutes=complete,max_p95_C=max(p95,default=None),phases=phases,
                failed=[k for k,v in checks.items() if not v],eligible_for_review=all(checks.values()))


def accounting(text,mode,initial,row,prior):
    """Keep a fixed 1:7 launch distinct from production with a warm rollback."""
    if mode=="cloth":
        require(not prior or prior["worker_exit"]!=0)
        if not re.search(r"^Pacing ",text,re.M):
            # Only cx.device's ordinary --light path has both booleans and
            # no Pacing marker. It emits no qualified production minutes.
            stamp, = re.findall(r"^Device measurements (.+)$",text,re.M)
            meta = json.loads(stamp)
            require(meta.get("light") is True and meta.get("paced") is True and
                    meta["elapsed_s"]==row["elapsed_s"] and meta["exit"]==row["worker_exit"] and
                    not re.search(r"^(?:Restore |Production minute )",text,re.M))
            return dict(requested_rest=7,kind="recovery" if prior else "fixed",intervals=None)
        # Reconstruct the launch order from run_records before allowing a
        # qualified mode. A stopped invocation gets a fixed-cap recovery.
        require(not prior)
    return dict(requested_rest=initial,kind="qualified",
                intervals=minutes(text,mode,initial,row["elapsed_s"]))


def summarize(key,rows):
    seconds = sum(r["elapsed_s"] for r in rows)
    suspended = sum(r["rest_s"] for r in rows)
    total = sum(r["saved"] for r in rows)
    require(rows and len({r["launch"] for r in rows})==len(rows) and
            all(0<=r["rest_s"]<r["elapsed_s"] and r["saved"]>=0 for r in rows))
    return dict(study=key,unit="completed action" if key==CPU else "new exchange",runs=rows,
                total=total,elapsed_s=round(seconds,3),suspended_pct=round(100*suspended/seconds,2),
                per_hour=round(total*3600/seconds,3))


def report(key):
    records = []
    if key==CPU:
        pattern,mode = "cxpace02-public-*.log","cpu"
        source = "cxpace02_native"
    elif key in CELLS:
        from cxcloth.run_records import extract
        records = list(csv.DictReader(StringIO(extract(key))))
        pattern,mode = f"gpu-cloth-block-{key}-full-resume-*.log","cloth"
        source = "cxpace01_cloth_full"
    else:
        raise ValueError("Undefined panel")
    approval = (ROOT/"cx/results"/(source+".json")).read_bytes()
    initial = json.loads(approval)["primary"]["approved"]
    rows = []
    for log in sorted(OUTPUT.glob(pattern)):
        raw = log.read_bytes()
        text = raw.decode()
        row = cpu_row(text) if mode=="cpu" else device_row(text,records)
        row["log_sha256"] = sha(raw)
        if mode=="cloth":
            require(len(rows)<len(records) and row["launch"]==records[len(rows)]["run"])
        row.update(accounting(text,mode,initial,row,rows[-1] if rows else None))
        rows.append(row)
    require(mode=="cpu" or len(rows)==len(records))
    return dict(**summarize(key,rows),approval_sha256=sha(approval))


if __name__=="__main__":
    op,key = sys.argv[1:]
    if op=="report":
        from . import cool
        cool.MODULES += ("cx.sustained",)
        sys.argv[1:] = ["--light","cx.sustained","read",key]
        cool.main()
    elif op=="read":
        print(json.dumps(report(key),sort_keys=True,indent=2,allow_nan=False))
    else:
        raise ValueError("Use report and a qualified panel")
