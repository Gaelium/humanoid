"""Bounded timing trials on the companion alone. No new credit, no change to the primary."""
import json
import re
import sys
import time
from unittest.mock import patch

from . import twin
from .co_run import require,ROOT,sha
from .feed import save
from .reference import git

BATCH = "cxtwin02"
STEPS = ((7,5),(5,3),(3,2))
ORDER = [(task,ratio) for slow,fast in STEPS for task,ratio in
         (("drawer",slow),("drawer",fast),("cup",fast),("cup",slow))]
BOUND = ("control_sha256","tape_sha256","result_sha256","credit","frames","duration")
FILES = ("TWIN_RATE.md","twin_rate.py","twin_rate.sh","twin.py","cool.py","twin_read.py",
         "pace_work.py","core_watch.py","quiet.py","co_run.py")


def source():
    result = {}
    for name in FILES:
        file = ROOT/"cx"/name
        require(file.resolve()==file and file.read_bytes()==git("show","HEAD:cx/"+name))
        result[name] = sha(file.read_bytes())
    return result


def decode(name):
    require(re.fullmatch("rate([0-9]|1[01])",name))
    return int(name[4:])


def reference(case):
    d = json.loads((ROOT/"cx/results/cxpace02_native.json").read_bytes())
    require(not d["whole_run_veto"])
    r, = [r for r in d["primary"]["rows"] if r["case"]==case and r["ratio"]==7]
    return {k:r[k] for k in BOUND}


def fallback(temp,worker):
    return temp>=83 or worker>=70


class Watch(twin.Meter):
    def observe(self,now,temp,worker,paused,load):
        super().observe(now,temp,worker,paused,load)
        if fallback(temp,worker):
            self.ratio = 7.


def run(folder,key):
    twin.prepare(folder,key)
    from .pace_work import native
    case,ratio = ORDER[decode(key)]
    ref,files = reference(case),source()
    solve = native(case,folder)
    clock,cpu = time.perf_counter(),time.process_time()
    results = solve()
    wall,cost = time.perf_counter()-clock,time.process_time()-cpu
    require(all(results[k]==v for k,v in ref.items()))
    save(folder/"result.json",dict(batch=BATCH,name=key,ratio=ratio,case=case,
          cpu_s=cost,wall_s=wall,values=results,additional_task_rows=0,sources=files))


def acceptable(t):
    return (t["peak_package_C"]<83 and t["peak_guard_C"]<70 and t["peak_worker_C"]<=68
            and t["native"]["overlap"]["peak_logged_C"]<85 and t["p95_C"]<=65
            and t["native"]["change_pp"]>=-2. and t["max_gap_ms"]<=1000.)


def read(folder):
    from .twin_read import measured
    g,d = measured(folder)
    key = d["name"]
    require(key==g["name"]==folder.name.split("-")[0] and d["batch"]==BATCH and d["additional_task_rows"]==0)
    case,ratio = ORDER[decode(key)]
    require((case,ratio)==(d["case"],d["ratio"]) and 0.<d["cpu_s"]<=d["wall_s"]<=g["elapsed_s"] and
            all(d["values"][k]==x for k,x in reference(case).items()))
    return dict(**d,guard=g,elapsed_s=g["elapsed_s"],eligible=acceptable(g))


def tier(rows,n):
    require(len(rows)==4 and [(v["case"],v["ratio"]) for v in rows]==ORDER[4*n:4*n+4])
    a,b,c,d = rows
    def ratio(key):
        return (a[key]+d[key])/(b[key]+c[key])
    drawer,cup = a["wall_s"]/b["wall_s"],d["wall_s"]/c["wall_s"]
    ok = (all(t["eligible"] for t in rows) and min(drawer,cup)>1. and
          min(ratio("wall_s"),ratio("elapsed_s"))>=1.1)
    return dict(ratios=list(STEPS[n]),drawer=drawer,cup=cup,work=ratio("wall_s"),
                full=ratio("elapsed_s"),cpu=ratio("cpu_s"),eligible=ok)


def report():
    groups = {}
    for p in twin.BASE.glob("rate*-*"):
        require(re.fullmatch("rate[0-9]+-[0-9a-f]{32}",p.name) and p.resolve()==p)
        index = decode(p.name.split("-")[0])
        require(index not in groups)
        groups[index] = p
    require(sorted(groups)==list(range(len(groups))))
    rows,tiers,interrupted,allowed = [],[],None,True
    for i in range(len(groups)):
        require(allowed)
        if not (groups[i]/"end.json").is_file():
            interrupted = groups[i].name
            allowed = False
            continue
        rows.append(read(groups[i]))
        allowed = rows[-1]["eligible"]
        if i%4==3:
            tiers.append(tier(rows[-4:],i//4))
            allowed = tiers[-1]["eligible"]
    if rows:
        common = rows[0]["sources"]
        require(all(r["sources"]==common for r in rows))
    return dict(batch=BATCH,rows=rows,tiers=tiers,interrupted=interrupted,
                advance=allowed and len(rows)<len(ORDER),additional_task_rows=0)


def launch(key):
    i = decode(key)
    prior = report()
    require(prior["advance"] and len(prior["rows"])==i)
    if i:
        require(prior["rows"][-1]["sources"]==source())
    else:
        source()
    ratio = ORDER[i][1]
    with patch.dict(twin.TASKS,{key:("cx.twin_rate",480.)}),patch.object(Watch,"ratio",float(ratio)), \
            patch.object(twin,"Meter",Watch):
        twin.launch(key)


if __name__=="__main__":
    name, = sys.argv[1:]
    if name=="report":
        print(json.dumps(report(),sort_keys=True,allow_nan=False,indent=2))
    elif "-" in name:
        require(re.fullmatch("rate[0-9]+-[0-9a-f]{32}",name))
        run(twin.BASE/name,name.split("-")[0])
    else:
        launch(name)
