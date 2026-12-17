"""Reconcile conservative box masks with the native pairs and both host guards."""
import json
import re
import sys

import numpy as np

from . import twin
from .box_data import extract,screened
from .box_device import ORDER
from .co_report import NATIVE,read,parse,native,activity
from .co_run import JOBS,ROOT,require,sha
from .coupled_read import clocks,log
from .twin_read import measured
from cxcloth.run_records import reconcile


def control(name):
    require(re.fullmatch("boxes-[0-9a-f]{32}",name))
    folder = twin.BASE/name
    raw,output = measured(folder)
    check,data = extract(folder)
    require(output==check and output["comparison"]["native_near"]==int(data["near"].sum()))
    eligible = raw["p95_C"]<=65 and raw["peak_worker_C"]<=68 and raw["native"]["change_pp"]>=-2.
    if "planes" in output:
        from .box_long import PASSES,SHORT
        require(output["pilot"]==SHORT==sha(read(ROOT/"cx/results/cxbox01_short.json")) and
                output["library"]["binary"]==sha(read(folder/"planes.so")) and
                output["library"]["source"]==sha(read(ROOT/"cx/box_planes.c")) and
                output["stress"]["total"]==28 and output["stress"]["omitted"]==0)
        eligible &= raw["elapsed_s"]>=90.
        for method in ("comparison","planes"):
            d = output[method]
            require(d["passes"]==len(d["pass_us"])==PASSES and
                    d["ordered_hash"]==output["comparison"]["ordered_hash"])
            for j,k in enumerate(("cpu_us_native","cpu_us_checked")):
                require(sum(s[j] for s in d["pass_us"])/PASSES==d[k]>0)
            require(d["cpu_ratio"]==d["cpu_us_native"]/d["cpu_us_checked"])
    return dict(**raw,batch="cxbox01",results=output,eligible=eligible)


def aggregate(phases):
    require(tuple((p["batch"],p["queued"]) for p in phases)==ORDER)
    result = {}
    for batch,queued in dict.fromkeys(ORDER):
        group = [v for v in phases if v["batch"]==batch and v["queued"]==queued]
        n = sum(p["states"] for p in group)
        t = sum(p["wall_s"] for p in group)
        def mean(k):
            return sum(p["wall_s"]*p[k] for p in group)/t
        result[("queued" if queued else "sync")+str(batch)] = dict(states=n,states_s=n/t,
            wall_us=1.e6*t/n,cpu_us=1.e6*sum(p["cpu_s"] for p in group)/n,
            mean_GPU_pct=mean("mean_GPU_pct"),mean_W=mean("mean_W"))
    return result


def report(name):
    require(re.fullmatch("boxes-[0-9a-f]{32}",name))
    folder = JOBS/"cxdual01"/name
    info = read(ROOT/"cx/results/cxbox01_control.json")
    prior = json.loads(info)
    require(prior["eligible"] and prior==control(prior["folder"]))
    _,d = extract(twin.BASE/prior["folder"])
    raw,out = (read(folder/p) for p in ("device.csv","result.json"))
    start,end = (json.loads(read(folder/p)) for p in ("start.json","end.json"))
    r = json.loads(out)
    require(sha(raw)==end["guard"] and sha(out)==end["result"] and r["control_sha256"]==sha(info)
            and start["task"]==r["task"]=="boxes" and start["ratio"]==1. and r["policy"]["policy"]=="block"
            and r["stress"]["omitted"]==0 and r["stress"]["total"]==28)
    text,device = log(folder)
    reconcile(raw,device)
    require(device["exit"]==0 and device["light"] and device["paced"])
    path = folder/"mask.npy"
    require(r["mask_sha256"]==sha(read(path)))
    mask = np.load(path,allow_pickle=False)
    require(screened(d,mask)==r["screen"] and r["screen"]["omitted"]==0)
    rows = parse(raw)
    t0,t1 = rows[0]["utc"],rows[-1]["utc"]
    previous = t0
    series = []
    for p in r["records"]:
        require(previous<=p["begin"]<p["end"]<=t1 and p["states"]==64*p["passes"] and
                p["passes"]>=4 and 12.<=p["wall_s"] and abs(p["end"]-p["begin"]-p["wall_s"])<.05)
        series.append(dict(**p,**activity(rows,p["begin"],p["end"])))
        previous = p["end"]
    time = end["stop"]-start["start"]
    require(0.<=time-(t1-t0)<=2.)
    duty = native(NATIVE,t0,t1,monotonic=True)
    cost = 100.*end["cpu_ns"]*1.e-9/time
    return dict(**clocks(rows,t0,t1),batch="cxbox01",folder=name,files=start["files"],
       additional_sources=r["sources"],guard_sha256=end["guard"],result_sha256=end["result"],
       native=duty,observed_process_pct=cost,eligible=0.<cost<=12.5 and duty["change_pp"]>=-2.,
       peak_worker_MiB=device["peak_worker_MiB"],log_sha256=sha(text),screen=r["screen"],
       mask_sha256=r["mask_sha256"],stress=r["stress"],cpu_warp_screen_us=r["cpu_screen_us"],
       rates=aggregate(series),phases=series,additional_task_rows=0)


def recheck(name):
    """Validate the actual retained pairs again under the original MuJoCo."""
    require(re.fullmatch("recheck-[a-f0-9]{32}",name))
    cpu,gpu = (read(ROOT/"cx/results"/f"cxbox01_{key}.json") for key in ("control","device"))
    ref,trial = map(json.loads,(cpu,gpu))
    require(ref["eligible"] and trial["eligible"] and trial==report(trial["folder"]))
    raw,out = measured(twin.BASE/name)
    require(out["control"]==sha(cpu) and out["device"]==sha(gpu) and
            out["name"]==raw["name"]=="recheck" and out["additional_task_rows"]==0)
    baseline = ref["results"]["comparison"]
    checked = out["checked"]
    require(checked["kept"]==trial["screen"]["retained"] and
            all(checked[k]==baseline[k] for k in
                ("ordered_hash","pair_hash","native_near","frames","per_frame","all_pairs")))
    ratios = {}
    for key,r in trial["rates"].items():
        cost = r["wall_us"]+checked["cpu_us_checked"]
        ratios[key] = checked["cpu_us_native"]/cost
        require(cost==out["estimated_us"][key])
    require(ratios==out["projected_speedup"])
    valid = raw["p95_C"]<=65 and raw["peak_worker_C"]<=68 and raw["native"]["change_pp"]>=-2.
    return dict(**raw,**{k:v for k,v in out.items() if k!="name"},eligible=valid,
                screen_pass={k:valid and v>=1.10 for k,v in ratios.items()})


if __name__=="__main__":
    op,key = sys.argv[1:]
    options = dict(control=control,report=report,recheck=recheck)
    require(op in options)
    print(json.dumps(options[op](key),indent=2,sort_keys=True,allow_nan=False))
