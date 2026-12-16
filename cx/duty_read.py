"""Measure the useful exchanges, guard receipts and native duty for cxduty01."""
from datetime import datetime,timezone
import json
import re
import sys

from .co_report import NATIVE,native,parse,read
from .coupled_read import clocks,log
from .duty import CONTROLS,JOBS,ROOT,RATIOS,START,STRIDE,require,sha
from cxcloth.run_records import reconcile


def load(p):
    return json.loads(read(p))


def aggregate(rows,valid):
    require(len(rows)==len(RATIOS))
    rates = {}
    for level in (1.,.5,0.):
        group = [r for r in rows if r["ratio"]==level]
        if not group:
            continue
        count = sum(r["n"] for r in group)
        total = sum(r["wall_s"] for r in group)
        def avg(k):
            return sum(r["wall_s"]*r[k] for r in group)/total
        rates[str(level)] = dict(exchanges=count,exchanges_s=count/total,wall_s=total,
             GPU_pct=avg("mean_GPU_pct"),power_W=avg("mean_W"),
             CPU_pct=100*sum(r["cpu_s"] for r in group)/total,
             valid=all(r["gate"]["valid"] and r["p95_C"]<=65 and r["peak_core_C"]<=68
                       and r["peak_GPU_C"]<=67 and r["min_free_MiB"]>=3072 for r in group))
    best = 1.
    reference = rates["1.0"]
    if valid and reference["valid"] and tuple(r["ratio"] for r in rows)==RATIOS:
        for candidate in (.5,0.):
            sample = rates[str(candidate)]
            if not sample["valid"]:
                break
            if sample["exchanges_s"]>=1.1*rates[str(best)]["exchanges_s"]:
                best = candidate
    return rates,best


def report(key):
    require(re.fullmatch("duty-[a-f0-9]{32}",key))
    folder = JOBS/"cxdual01"/key
    text,device = log(folder)
    begin,end,result = (load(folder/(name+".json")) for name in ("start","end","result"))
    raw = read(folder/"device.csv")
    reconcile(raw,device)
    require(device["exit"]==0 and device["light"] and device["paced"] and
            end["guard"]==sha(raw) and end["result"]==sha(read(folder/"result.json")) and
            begin["task"]==result["task"]=="duty" and begin["ratio"]==1. and
            result["wait"]["policy"]=="block" and len(result["signatures"])==20)
    historical = read(ROOT/"cxcloth/results/cxcloth09_deep8_grip.json")
    original = json.loads(historical)
    require(sha(historical)==result["control"]==CONTROLS["deep8"][1] and
            result["signatures"][-1]==original["progress"]["chain_sha256"] and
            result["end"]==original["terminal_rigid_sha256"] and result["clock"]==original["clock"])
    rows = parse(raw)
    start,stop = rows[0]["utc"],rows[-1]["utc"]
    duration = end["stop"]-begin["start"]
    require(0<=duration-(stop-start)<2. and duration<=begin["timeout"]+1.)
    cpu = native(NATIVE,start,stop,monotonic=True)
    primary = clocks(rows,start,stop)
    feeder = 100.*end["cpu_ns"]*1.e-9/duration
    phases = []
    failed,last = False,start
    for i,r in enumerate(result["phases"]):
        left,right = (load(folder/f"reply-{j}.json") for j in (i,i+1))
        require(r==load(folder/f"phase-{i}.json") and r["index"]==i and
                r["ratio"]==left["ratio"]==(1. if failed else RATIOS[i]) and
                left["failed"]==failed and left["stage"]==i and right["stage"]==i+1 and
                r["first"]==START+i*STRIDE and r["n"]==STRIDE and
                left["applied"]<=r["start"]<r["stop"]<=right["applied"] and
                last<=r["begin"]<r["end"]<=stop and
                abs(r["wall_s"]-r["end"]+r["begin"])<.05)
        stats = clocks(rows,r["begin"],r["end"])
        gate = right["previous"]
        require(abs(gate["count"]-stats["samples"])<=3)
        failed |= not gate["valid"]
        require(right["failed"]==failed)
        last = r["end"]
        phases.append(dict(**stats,n=r["n"],ratio=r["ratio"],first=r["first"],cpu_s=r["cpu_s"],
                      exchanges_s=STRIDE/r["wall_s"],gate=gate))
    valid = 0.<feeder<=12.5 and cpu["change_pp"]>=-2.
    rates,best = aggregate(phases,valid)
    return dict(**primary,batch="cxduty01",folder=key,elapsed_s=duration,observed_process_pct=feeder,
        begin_utc=datetime.fromtimestamp(start,timezone.utc).isoformat(),guard_sha256=end["guard"],
        result_sha256=end["result"],source=begin["files"],additional_sources=result["files"],
        terminal_chain=result["signatures"][-1],log_sha256=sha(text),phases=phases,matched=True,
        peak_worker_MiB=device["peak_worker_MiB"],native=cpu,rates=rates,blocked=failed,eligible=valid,
        best=best,advance=best<1.,additional_task_rows=0)


if __name__=="__main__":
    key, = sys.argv[1:]
    print(json.dumps(report(key),indent=2,sort_keys=True,allow_nan=False))
