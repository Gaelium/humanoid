"""Apply only a qualified companion speed to the unchanged cxjoin workers."""
import json
from pathlib import Path
import re
import sys
import time
from unittest.mock import patch

from . import co_run, join, join_recovery, twin, twin_rate
from .co_run import require, ROOT, sha
from .co_report import read
from .feed import save
from .reference import git

FILES = ("cx/join_pace.py","cx/join_pace.sh","cx/JOIN_PACE.md","cx/results/cxtwin02.json")


def qualified(receipt):
    require(receipt["batch"]=="cxtwin02" and not receipt["advance"])
    rows,tiers = receipt["rows"],receipt["tiers"]
    require(len(rows)<=12 and len(tiers)==len(rows)//4)
    opening = 7
    for i,r in enumerate(rows):
        require((r["case"],r["ratio"])==twin_rate.ORDER[i])
        require(r["eligible"]==twin_rate.acceptable(r["guard"]))
        require(r["eligible"] or i==len(rows)-1)
        if i%4==3:
            t = twin_rate.tier(rows[i-3:i+1],i//4)
            require(t==tiers[i//4] and opening==t["ratios"][0])
            if t["eligible"]:
                opening = t["ratios"][1]
            else:
                require(i==len(rows)-1)
    return opening


def allowance():
    src = join.sources(FILES)
    raw = read(ROOT/FILES[-1])
    evidence = json.loads(raw)
    require(sha(raw)==src["files"][FILES[-1]])
    speed = qualified(evidence)
    active = twin_rate.source()
    require(all(r["sources"]==active and all(r["values"][k]==v for k,v in twin_rate.reference(r["case"]).items())
                for r in evidence["rows"]))
    return speed,src


def task(kind,index,code):
    require(kind in ("view","watch"))
    name = ("join" if kind=="view" else "joinwatch")+index+code
    module = join if kind=="view" else join_recovery
    require(module.job(name)==(int(index),code))
    return name,module.__name__


def resource(g):
    warm = twin_rate.fallback(g["peak_package_C"],max(g["peak_worker_C"],g["peak_guard_C"]))
    duty = g["native"]["change_pp"]
    ok = (g["peak_package_C"]<85 and g["peak_worker_C"]<=68 and g["peak_guard_C"]<70
          and g["native"]["overlap"]["peak_logged_C"]<85 and g["p95_C"]<=65
          and (g["elapsed_s"]<60 or duty>=-2.) and g["max_gap_ms"]<=1000.)
    return dict(warning=warm,eligible=ok)


def report(folder):
    from .twin_read import measured
    guard,data = measured(folder)
    start = json.loads(read(folder/"profile.json"))
    end = json.loads(read(folder/"clock.json"))
    q = start["qualified"]
    rev = start["source"]["revision"]
    require(re.fullmatch("[0-9a-f]{40}",rev))
    blobs = {p:git("show",rev+":"+p) for p in FILES}
    require(start["source"]["files"]=={p:sha(d) for p,d in blobs.items()})
    require(end["done"] and end["profile"]==sha(read(folder/"profile.json"))
            and end["samples"]==guard["hashes"]["samples.csv"]
            and q==qualified(json.loads(blobs[FILES[-1]])) and start["opening"]==q
            and data["name"]==guard["name"]==start["name"])
    warning = None
    for line in read(folder/"samples.csv").decode().splitlines():
        t,p,w,g,_ = map(float,line.split(","))
        if twin_rate.fallback(p,max(w,g)):
            warning = t
            break
    status = resource(guard)
    require(status["warning"]==(warning is not None) and end["closing"]==(7 if warning is not None else q))
    return dict(**status,folder=folder.name,guard=guard,opening=q,closing=end["closing"],
        warning_s=warning,source=start["source"],profile=end["profile"],last=end["last"],
        cpu_s=data["cpu_s"],wall_s=data["wall_s"],cpu_pct=100*data["cpu_s"]/data["wall_s"])


def admit():
    latest = max(twin.BASE.glob("join*-*/profile.json"),key=lambda p:p.stat().st_mtime_ns,default=None)
    if latest:
        d = report(latest.parent)
        require(d["eligible"],"Review the previous exposure before using faster pacing")
        if d["warning"]:
            require(d["last"] is not None and co_run.ambient()>=d["last"]+6,"Wait for five fresh complete minutes after a warning")


def launch(kind,index,code):
    name,module = task(kind,index,code)
    speed,src = allowance()
    require(speed in (2,3,5),"Use the original 1:7 launcher")
    admit()
    meters = []
    class Watch(twin_rate.Watch):
        ratio = float(speed)
        def __init__(self,identity,limit,stream):
            super().__init__(identity,limit,stream)
            self.folder = Path(stream.name).parent
            require(self.folder.parent==twin.BASE and self.folder.name.split("-")[0]==name)
            save(self.folder/"profile.json",dict(name=name,qualified=speed,opening=self.ratio,source=src))
            meters.append(self)
    try:
        with patch.object(twin,"Meter",Watch):
            join.launch(name,module)
    finally:
        stop = time.time()
        if meters:
            meter, = meters
            folder = meter.folder
            done = (folder/"end.json").exists()
            try:
                last = co_run.ambient()
            except (RuntimeError,OSError,ValueError):
                last = None
            save(folder/"clock.json",dict(done=done,upper_utc=stop,last=last,closing=meter.ratio,
                 profile=sha(read(folder/"profile.json")),samples=sha(read(folder/"samples.csv"))))


if __name__=="__main__":
    if sys.argv[1]=="report":
        key, = sys.argv[2:]
        require(re.fullmatch("join(watch)?[0-9]{1,2}[ksiumfvr]-[a-f0-9]{32}",key))
        print(json.dumps(report(twin.BASE/key),sort_keys=True,indent=2,allow_nan=False))
    else:
        a,b,c = sys.argv[1:]
        launch(a,b,c)
