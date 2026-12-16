"""Independent timing and host audit for the two registered serial feedback loads."""
from datetime import datetime,timezone
import json
import re
import sys
from pathlib import Path

from .co_report import NATIVE,activity,native,parse,read
from .coupled_load import LEVELS,JOBS,ROOT,require,sha
from .pace_work import CONTROLS
from cxcloth.run_records import reconcile


def log(folder):
    text = [p for p in (ROOT/".local/cx01/jobs").glob("cxdual01-"+folder.name.split("-")[0]+"-*.log")
            if ("Companion "+folder.name+" native minute ") in read(p).decode()]
    p, = text
    raw = read(p)
    value, = re.findall(r"^Device measurements (.+)$",raw.decode(),re.M)
    return raw,json.loads(value)


def eligible(r):
    return (r["p95_C"]<=65 and r["peak_package_C"]<85 and r["peak_core_C"]<=68
            and r["peak_GPU_C"]<=67 and r["min_free_MiB"]>=3072
            and 0<r["observed_process_pct"]<=12.5 and r["native"]["change_pp"]>=-2.)


def clocks(rows,t0,t1):
    report = activity(rows,t0,t1)
    chosen = [r for r in rows if t0<=r["utc"]<=t1]
    require(chosen)
    return dict(**report,wall_s=t1-t0,peak_GPU_C=max(r["temp"] for r in chosen),
                peak_package_C=max(r["cpu"] for r in chosen),peak_core_C=max(r["core_worker"] for r in chosen),
                min_free_MiB=min(r["free"] for r in chosen),samples=len(chosen),
                p95_C=sorted(r["cpu"] for r in chosen)[(95*len(chosen)-1)//100])


def inspect(folder):
    require(folder.resolve()==folder and folder.parent==JOBS/"cxdual01")
    start,end = (json.loads(read(folder/(k+".json"))) for k in ("start","end"))
    raw,out = (read(folder/p) for p in ("device.csv","result.json"))
    data = json.loads(out)
    name = start["task"]
    require(name==data["task"] and name in LEVELS and folder.name.startswith(name+"-")
            and sha(raw)==end["guard"] and sha(out)==end["result"] and start["ratio"]==LEVELS[name]
            and data["case"]=="deep8" and data["additional_task_rows"]==0)
    text,measurement = log(folder)
    reconcile(raw,measurement)
    require(measurement["exit"]==0 and measurement["light"] and measurement["paced"] and
            b"Verified worker wait policy {'policy': 'block'" in text and
            b"deep8 replay 9482 active ticks, stop before 47201" in text)
    control = read(ROOT/"cxcloth/results/cxcloth09_deep8_grip.json")
    target = json.loads(control)["progress"]
    require(sha(control)==CONTROLS["deep8"][1] and data["values"]==dict(
            control_sha256=sha(control),result_sha256=target["chain_sha256"],
            restored=9482,exchanges=200,shell_steps=12000))
    require(len(list((folder/"replay").glob("block-*.npz")))==49)
    rows = parse(raw)
    t0,t1 = rows[0]["utc"],rows[-1]["utc"]
    length = end["stop"]-start["start"]
    r = data["fresh"]
    require(t0<=data["begin"]<=r["begin"]<r["end"]<=data["end"]<=t1 and
            0.<=length-(t1-t0)<=2. and 0.<length<=start["timeout"]+1.
            and 0.<r["cpu_s"]<=r["wall_s"]+.01 and abs(r["wall_s"]-r["end"]+r["begin"])<.05)
    full = clocks(rows,t0,t1)
    cpu = native(NATIVE,t0,t1,monotonic=True)
    fresh = clocks(rows,r["begin"],r["end"])
    fresh.update(exchanges_s=200./r["wall_s"],steps_s=12000./r["wall_s"],
                 process_pct=100.*r["cpu_s"]/r["wall_s"])
    result = dict(batch=data["batch"],task=name,folder=folder.name,case="deep8",ratio=start["ratio"],
        first=start["first"],additional_task_rows=0,begin_utc=datetime.fromtimestamp(t0,timezone.utc).isoformat(),
        elapsed_s=length,observed_process_pct=100.*end["cpu_ns"]*1.e-9/length,native=cpu,**full,
        peak_worker_MiB=measurement["peak_worker_MiB"],guard_sha256=end["guard"],result_sha256=end["result"],
        log_sha256=sha(text),values=data["values"],files=start["files"],source=data["source"],fresh=fresh,
        pre_run_s=data["begin"]-t0,setup_and_replay_s=r["begin"]-data["begin"],tail_s=t1-r["end"],
        gross_exchanges_s=200./length)
    result["eligible"] = eligible(result)
    if name=="weave":
        base = checked_control()
        require(base["values"]==result["values"] and base["files"]==result["files"]
                and base["source"]==result["source"])
        speed = fresh["exchanges_s"]/base["fresh"]["exchanges_s"]
        result.update(speedup=speed,gross_speedup=base["elapsed_s"]/length,
                      advance=bool(speed>=1.1 and result["eligible"]))
    return result


def checked_control():
    raw = read(ROOT/"cx/results/cxdual01_shell.json")
    base = json.loads(raw)
    require(base["task"]=="shell" and base["eligible"] and
            base==inspect(JOBS/"cxdual01"/base["folder"]),"Verified same-load 1:7 control required")
    return base


if __name__=="__main__":
    key, = sys.argv[1:]
    require(Path(key).name==key and re.fullmatch("(?:shell|weave)-[a-f0-9]{32}",key))
    print(json.dumps(inspect(JOBS/"cxdual01"/key),sort_keys=True,indent=2,allow_nan=False))
