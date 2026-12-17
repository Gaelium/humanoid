"""Authenticate the lower-load CPU and GPU preflight masks."""
import json
import re
import sys

from .box_warm import JOBS,ROOT,STOP,require,sha
from .box_read import read,control,clocks,log,native,NATIVE,reconcile,parse
from .stopped import interrupted


def summary(name):
    require(re.fullmatch("warmboxes-[a-f0-9]{32}",name))
    parent = read(ROOT/"cx/results/cxbox01_control.json")
    prior = json.loads(parent)
    require(prior["eligible"] and prior==control(prior["folder"]))
    stopped = read(ROOT/"cx/results/cxbox01_stop.json")
    require(sha(stopped)==STOP and interrupted(json.loads(stopped)["folder"])==json.loads(stopped))
    folder = JOBS/"cxdual01"/name
    raw,out = (read(folder/k) for k in ("device.csv","result.json"))
    start,end = (json.loads(read(folder/k)) for k in ("start.json","end.json"))
    d = json.loads(out)
    require(start["task"]==d["task"]=="warmboxes" and start["ratio"]==7. and d["stop"]==STOP and
            end["guard"]==sha(raw) and end["result"]==sha(out) and sha(parent)==d["control"] and
            d["stress"]==prior["results"]["stress"] and d["screen"]["omitted"]==0 and
            d["screen"]["retained"]==prior["results"]["planes"]["kept"] and d["policy"]["policy"]=="block")
    text,device = log(folder)
    reconcile(raw,device)
    require(device["exit"]==0 and device["light"] and device["paced"])
    rows = parse(raw)
    a,b = rows[0]["utc"],rows[-1]["utc"]
    duty = native(NATIVE,a,b,monotonic=True)
    stats = clocks(rows,a,b)
    cpu = 100.*end["cpu_ns"]*1.e-9/(end["stop"]-start["start"])
    valid = 0.<cpu<=12.5 and stats["p95_C"]<=65 and stats["peak_core_C"]<=68 and duty["change_pp"]>=-2.
    return dict(**stats,folder=name,files=start["files"],guard_sha256=end["guard"],
       result_sha256=end["result"],native=duty,observed_process_pct=cpu,eligible=valid,
       peak_worker_MiB=device["peak_worker_MiB"],log_sha256=sha(text),**d)


if __name__=="__main__":
    name, = sys.argv[1:]
    print(json.dumps(summary(name),indent=2,sort_keys=True,allow_nan=False))
