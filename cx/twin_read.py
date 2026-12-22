"""Verify the two native workers over aligned intervals using the original observation clocks."""
import json
import sys
import re
from datetime import datetime, timezone
from math import isfinite

from .co_report import native,read,NATIVE
from .twin import BASE,reference,require,sha


def measured(folder):
    start,end = (json.loads(read(folder/(name+".json"))) for name in ("start","end"))
    if "schedule" in start:
        from .isolated_read import measured as isolated
        return isolated(folder, start, end)
    raw = {p:read(folder/p) for p in ("samples.csv","result.json","thermal.csv")}
    require({p:sha(data) for p,data in raw.items()}==end["files"])
    samples = [[float(x) for x in row.split(",")] for row in raw["samples.csv"].decode().splitlines()]
    elapsed = end["stop"]-start["start"]
    require(0.<elapsed<=start["timeout"]+1. and 0.<=elapsed-samples[-1][0]<=2.)
    require(all(isfinite(s) and 0.<t<85. and 0.<min(w,g)<=max(w,g)<76. and rest in (0.,1.)
                for s,t,w,g,rest in samples))
    gaps = [b[0]-a[0] for a,b in zip(samples,samples[1:])]
    require(0.<min(gaps) and max(gaps)<=1. and 0.<=samples[0][0]<1.)
    duty = native(NATIVE,start["start"],end["stop"],monotonic=True)
    active = sum(dt for dt,r in zip(gaps,samples[1:]) if r[-1]==0)
    return dict(folder=folder.name,name=start["name"],first=start["first"],files=start["files"],
                hashes=end["files"],native=duty,elapsed_s=elapsed,
                begin_utc=datetime.fromtimestamp(start["start"],timezone.utc).isoformat(),
                peak_package_C=max(r[1] for r in samples),peak_worker_C=max(r[2] for r in samples),
                peak_guard_C=max(r[3] for r in samples),max_gap_ms=1000.*max(gaps),
                unsuspended_pct=100.*active/elapsed,samples=len(samples),
                p95_C=sorted(r[1] for r in samples)[(len(samples)*95-1)//100]),json.loads(raw["result.json"])


def qualifies(report):
    return (9.<=report["work_cpu_pct"]<=13. and report["native"]["change_pp"]>=-2. and
            report["wall_ratio"]<=1.35 and report["p95_C"]<=65 and
            report["peak_package_C"]<85 and report["peak_worker_C"]<=68)


def drawer(key):
    require(re.fullmatch("drawer-[a-f0-9]{32}",key))
    summary,r = measured(BASE/key)
    old = reference()
    require(r["name"]==summary["name"]=="drawer" and r["additional_task_rows"]==0 and
            abs(r["wall_s"]-r["end"]+r["begin"])<.05 and 0.<r["cpu_s"]<=r["wall_s"] and
            all(r["values"][k]==old[k] for k in
                ("control_sha256","frames","credit","tape_sha256","result_sha256")))
    result = dict(**summary,additional_task_rows=0,batch="cxtwin01",values=r["values"],
                  work_cpu_pct=100.*r["cpu_s"]/r["wall_s"],cpu_s=r["cpu_s"],wall_s=r["wall_s"],
                  historical_wall_s=old["wall_s"],historical_cpu_s=old["cpu_s"],
                  wall_ratio=r["wall_s"]/old["wall_s"])
    result["eligible"] = qualifies(result)
    return result


if __name__=="__main__":
    name, = sys.argv[1:]
    print(json.dumps(drawer(name),indent=2,sort_keys=True,allow_nan=False))
