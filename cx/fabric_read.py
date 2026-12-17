"""Validate each paired movie against both CPU frame ledgers and original guard clocks."""
import json
import re
import sys

from .fabric_film import JOBS,ROOT,check,read,require,sha,twin
from .coupled_read import log,clocks
from .co_report import native,NATIVE,parse
from .twin_read import measured
from cxcloth.run_records import reconcile


def report(name):
    require(re.fullmatch("[a-z]+-[0-9a-f]{32}",name))
    key = name.split("-")[0]
    mode,stage,pattern = check(key)
    if mode=="decode":
        guard,r = measured(twin.BASE/name)
        src = read(ROOT/f"cx/results/cxfilm04_{pattern}_{stage}_render.json")
        source = json.loads(src)
        require(r["name"]==guard["name"]==key and source==report(source["folder"]) and
                r["receipt"]==sha(src) and r["decoded"]==source["frames"] and
                r["clip"]==source["images"]["comparison.mp4"])
        return dict(**guard,task=key,eligible=True,results=r)
    folder = JOBS/"cxdual01"/name
    start,end = (json.loads(read(folder/k)) for k in ("start.json","end.json"))
    raw,out = (read(folder/k) for k in ("device.csv","result.json"))
    r = json.loads(out)
    require(start["task"]==r["task"]==key and start["ratio"]==7. and
            end["result"]==sha(out) and end["guard"]==sha(raw) and
            "NVIDIA" in r["renderer"] and r["size"]==[1792,1008] and r["fps"]==25)
    text,d = log(folder)
    reconcile(raw,d)
    require(d["exit"]==0 and d["light"] and d["paced"])
    n = 296 if stage=="grip" else 449
    require(r["frames"]==(2 if mode=="preview" else n) and
            set(r["images"])==({"frame-0.png","frame-289.png"} if mode=="preview" else {"comparison.mp4"}))
    for file,digest in r["images"].items():
        require(sha(read(folder/file))==digest)
    for i,row in zip("01",r["ledgers"],strict=True):
        audit = json.loads(read(ROOT/f"cxcloth/results/cxcloth15_{pattern}{i}_{stage}_audit.json"))
        require(row["frames"]==n and row["matching_scores"] and all(audit[k]==v for k,v in row.items()))
    rows = parse(raw)
    a,b = rows[0]["utc"],rows[-1]["utc"]
    cpu = native(NATIVE,a,b,monotonic=True)
    return dict(**clocks(rows,a,b),folder=name,source=r["sources"],task=key,eligible=True,
         result_sha256=sha(out),guard_sha256=sha(raw),log_sha256=sha(text),native=cpu,ledgers=r["ledgers"],
         renderer=r["renderer"],frames=r["frames"],fps=r["fps"],size=r["size"],images=r["images"],
         peak_worker_MiB=d["peak_worker_MiB"],additional_task_rows=0,
         parent_process_pct=100.*end["cpu_ns"]*1.e-9/(end["stop"]-start["start"]))


if __name__=="__main__":
    key, = sys.argv[1:]
    print(json.dumps(report(key),sort_keys=True,indent=2,allow_nan=False))
