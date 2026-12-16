"""Read back independent GPU contact phases, including time while the worker was stopped."""
from datetime import datetime,timezone
import json
from pathlib import Path
import sys

from .co_report import activity,native,parse,read,NATIVE
from .feed import RATIOS,DURATION,JOBS,require,sha,check_history


def load(folder,key):
    return json.loads(read(folder/(key+".json")))


def calculate(phases):
    by_rate = {}
    for mode,ratio in dict.fromkeys((row["mode"],row["ratio"]) for row in phases):
        rows = [r for r in phases if r["mode"]==mode and r["ratio"]==ratio]
        wall = sum(r["wall_s"] for r in rows)
        exchanges = 24*sum(r["n"] for r in rows)
        name = f"{mode}-{ratio}"
        by_rate[name] = dict(exchanges=exchanges,wall_s=wall,exchanges_s=exchanges/wall,
                     CPU_pct=100*sum(r["cpu_s"] for r in rows)/wall,
                     GPU_pct=sum(r["mean_GPU_pct"]*r["wall_s"] for r in rows)/wall,
                     power_W=sum(r["mean_W"]*r["wall_s"] for r in rows)/wall,
                     event_pct=None if mode=="sync" else 100*sum(r["event_s"] for r in rows)/wall)
    return by_rate


def inspect(folder):
    start,end = (load(folder,n) for n in ("start","end"))
    raw = read(folder/"device.csv")
    out = read(folder/"result.json")
    data = json.loads(out)
    require(start["task"]==data["task"]=="contact" and sha(raw)==end["guard"] and sha(out)==end["result"]
            and data["states_sha256"]==sha(read(folder/"states.npz")) and
            data["policy"]["policy"]=="block" and data["additional_task_rows"]==0)
    monitor = parse(raw)
    t0,t1 = monitor[0]["utc"],monitor[-1]["utc"]
    duty = native(NATIVE,t0,t1,monotonic=True)
    timing = activity(monitor,t0,t1)
    proof = load(folder,"proof")
    require(proof["static"]["valid"] and all(proof[k]==v for k,v in data["proof"].items()))
    phases = []
    last = t0
    for i,r in enumerate(data["records"]):
        raw_phase = load(folder,f"phase-{i}")
        reply = load(folder,f"reply-{i}")
        require(r==raw_phase and r["index"]==i and reply["admit"] and
                reply["index"]==i and reply["ratio"]==r["ratio"]==RATIOS[i] and
                r["mode"]==("sync" if i in (0,len(RATIOS)-1) else "queued") and
                t1>=r["end"]>r["begin"]>=last and r["wall_s"]>=DURATION and
                0.<r["cpu_s"]<=r["wall_s"]+.01 and r["n"]>0 and
                abs(r["end"]-r["begin"]-r["wall_s"])<.05)
        selection = [m for m in monitor if r["begin"]<=m["utc"]<=r["end"]]
        require(len(selection)>=200 and r["n"]>=12)
        gate = check_history([(m["cpu"],m["core_worker"],m["temp"],m["free"]) for m in selection],r)
        check = activity(monitor,r["begin"],r["end"])
        info = {k:v for k,v in r.items() if k not in ("begin","end")}
        phases.append(dict(**info,**check,passed=gate,peak_C=max(m["cpu"] for m in selection),
                           peak_worker_C=max(m["core_worker"] for m in selection),
                           peak_GPU_C=max(m["temp"] for m in selection),
                           p95_C=sorted(m["cpu"] for m in selection)[(len(selection)*95-1)//100]))
        last = r["end"]
    require(phases)
    full = len(phases)==len(RATIOS)
    if not full:
        require(not phases[-1]["exact"] or not load(folder,f"reply-{len(phases)}")["admit"])
    same = all(p["exact"] for p in phases) and proof["exact"] and data["finish"]["exact"]
    duration = end["stop"]-start["start"]
    require(0.<duration<=start["timeout"]+1. and 0.<=duration-(t1-t0)<=2.)
    host = 100.*end["cpu_ns"]*1.e-9/duration
    rates = calculate(phases)
    eligible = (same and host<=12.5 and duty["change_pp"]>=-2. and
                all(x["CPU_pct"]<=12.5 for x in rates.values()))
    baseline = rates.get("queued-7",{}).get("exchanges_s")
    qualified = [k for k,d in rates.items() if k.startswith("queued-") and eligible and baseline and
                 d["exchanges_s"]>=1.1*baseline and all(p["passed"] for p in phases if k==f'{p["mode"]}-{p["ratio"]}')]
    return dict(batch=data["batch"],folder=folder.name,task=data["task"],complete=full,matched=same,files=start["files"],
                additions=data["source"],first=start["first"],elapsed_s=duration,observed_s=t1-t0,
                observed_process_pct=host,native=duty,begin_utc=datetime.fromtimestamp(t0,timezone.utc).isoformat(),
                peak_worker_MiB=max(r["worker"] for r in monitor),min_free_MiB=min(r["free"] for r in monitor),
                peak_GPU_C=max(r["temp"] for r in monitor),peak_package_C=max(r["cpu"] for r in monitor),
                peak_core_C=max(r["core_worker"] for r in monitor),peak_GPU_pct=max(r["util"] for r in monitor),
                guard_sha256=end["guard"],result_sha256=end["result"],control=data["control"],
                cpu_sha256=data["cpu_sha256"],proof=proof,finish=data["finish"],phases=phases,rates=rates,
                eligible=eligible,candidates=qualified,additional_task_rows=0,**timing)


if __name__=="__main__":
    name, = sys.argv[1:]
    require(Path(name).name==name and name.startswith("contact-"))
    print(json.dumps(inspect(JOBS/"cxdual01"/name),indent=2,sort_keys=True,allow_nan=False))
