"""Separate wall throughput from device occupancy. Read only completed or aborted guards."""
from collections import defaultdict
import csv
from io import StringIO
import json

from .co_report import read
from .co_run import JOBS,require,sha
from .overlap import interval,report


def device(data):
    rows = csv.DictReader(StringIO(data.decode()))
    prev = None
    total = defaultdict(float)
    peak = defaultdict(float)
    minimum = float("inf")
    for r in rows:
        t = float(r["s"])
        if prev:
            dt = t-float(prev["s"])
            require(prev["state"] in ("run","rest") and 0<dt<=1.001)
            total["wall_s"] += dt
            for k in ("util","power","bandwidth"):
                total[k] += dt*float(prev[k])
            total["awake_s"] += dt*(prev["state"]=="run")
        for k in ("cpu","temp","core_worker","worker"):
            peak[k] = max(peak[k],float(r[k]))
        minimum = min(minimum,float(r["free"]))
        prev = r
    require(prev and prev["state"] in ("run","rest","abort") and total["wall_s"]>0)
    return dict(**total,min_free=minimum,peak=dict(peak),stop=prev["state"]=="abort",sha256=sha(data))


def group(items):
    require(items)
    n = sum(r["wall_s"] for r in items)
    def avg(k):
        return sum(r[k] for r in items)/n
    return dict(invocations=len(items),abort=sum(x["stop"] for x in items),s=round(n,3),
        board_pct=round(avg("util"),3),W=round(avg("power"),3),bandwidth_pct=round(avg("bandwidth"),3),
        unsuspended_pct=round(100*avg("awake_s"),3),free_MiB=min(x["min_free"] for x in items),
        GPU_C=max(x["peak"]["temp"] for x in items),CPU_C=max(x["peak"]["cpu"] for x in items))


def capture():
    source = report(False)
    watches = []
    for p in (JOBS/"cxdual01").glob("*/start.json"):
        d = interval(p.parent)
        r = device(read(p.parent/"device.csv"))
        require(r["stop"]!=d["complete"])
        watches.append(dict(name=d["id"],start=d["start"],**r))
    watches.sort(key=lambda r:r["start"])
    selected = [r for r in watches if r["name"].startswith("g") and "grip" in r["name"]]
    rows = source["rows"][50:]
    def score(cases):
        n = len(cases)
        w,c = (sum(r[k] for r in cases) for k in ("wall_s","cpu_s"))
        return dict(n=n,wall_s=round(w,3),cpu_s=round(c,3),cpu_pct=round(100.*c/w,3),
                    cases_per_hour=round(3600*n/w,3))
    return dict(n=source["n"],last=source["last"],room_hash=source["provenance"],room_counts=source["counts"],
                primary=score(rows),last20=score(rows[-20:]),all_device=group(watches),
                grip_device=group(selected),watches=watches)


if __name__=="__main__":
    print(json.dumps(capture(),indent=2,sort_keys=True,allow_nan=False))
