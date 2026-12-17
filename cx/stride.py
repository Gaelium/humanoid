"""Measure the complete integrated task at adjacent CPU paces. No household score."""
from functools import lru_cache
import json
import re
import sys
from unittest.mock import patch

from . import join, overlap, twin, twin_rate
from .co_report import read
from .co_run import ROOT, require, sha
from .reference import git

BATCH = "cxtwin04"
CONTROL = "cx/results/cxjoin01_table.json"
FILES = join.FILES + (CONTROL, "cx/stride.py", "cx/stride.sh", "cx/STRIDE.md",
                      "cx/twin.py", "cx/twin_rate.py", "cx/co_run.py", "cx/cool.py",
                      "cx/quiet.py", "cx/twin_read.py", "cx/core_watch.py")
RATIOS = [r for a,b in twin_rate.STEPS for r in (a,b,b,a)]


def index(key):
    match = re.fullmatch(r"stride([0-9]|10|11)", key)
    require(match, "Unknown timing index")
    return int(match[1])


def projection(row):
    """All physical, sensory, decision and outcome fields, including the full tape."""
    return dict(binding=row["binding"], case=row["case"], code=row["code"], index=row["index"],
        plans=[{k:v for k,v in p.items() if k not in ("wall_s","cpu_s")} for p in row["plans"]],
        values={k:v for k,v in row["values"].items() if k not in ("plan_wall_s","plan_cpu_s")},
        tape={k:v for k,v in row["tape"].items() if k!="file"})


def digest(row):
    return sha(json.dumps(projection(row), sort_keys=True, allow_nan=False).encode())


def control(data):
    prior, = [r for r in json.loads(data)["rows"] if r["name"]=="join0i"]
    require(prior["values"]["strict"] and prior["tape"]["frames"]==348 and prior["index"]==0
            and prior["code"]=="i")
    return prior


def timed(folder,name):
    pos = index(name)
    evidence = join.sources(FILES)
    r = join.trial(folder,"join0i")
    prior = control(read(ROOT/CONTROL))
    require(r["source"]["files"]==prior["source"]["files"] and digest(prior)==digest(r),
            "Full-action projection mismatch")
    return dict(**r, comparison=evidence, ratio=RATIOS[pos], additional_task_rows=0)


@lru_cache(None)
def versions(revision):
    require(re.fullmatch(r"[a-f0-9]{40}",revision))
    blobs = {p:git("show",revision+":"+p) for p in FILES}
    return {p:sha(data) for p,data in blobs.items()}, control(blobs[CONTROL])


def checked(folder, pos):
    from . import replay
    from .twin_read import measured
    g,r = measured(folder)
    require(g["name"]==r["name"]==folder.name.split("-")[0] and index(g["name"])==pos
            and r["ratio"]==RATIOS[pos] and r["batch"]==BATCH and r["human_interventions"]==0
            and r["additional_task_rows"]==0 and 0.<r["cpu_s"]<=r["wall_s"]<=g["elapsed_s"])
    evidence = r["comparison"]
    files,prior = versions(evidence["revision"])
    require(evidence["files"]==files and r["source"]["files"]==prior["source"]["files"]
            and digest(prior)==digest(r))
    raw = read(folder/"observation.json")
    require(sha(raw)==r["observation"])
    rec = json.loads(raw)
    require(rec["tape"]==r["tape"] and rec["plans"]==r["plans"] and
            join.summarize(rec["raw"],r["binding"],r["plans"],r["tape"])==r["values"])
    replay.unpack(folder,dict(tape=r["tape"],duration=r["values"]["seconds"]))
    return dict(name=g["name"],ratio=r["ratio"],guard=g,elapsed_s=g["elapsed_s"],wall_s=r["wall_s"],
        cpu_s=r["cpu_s"],plan_cpu_s=r["values"]["plan_cpu_s"],cpu_pct=100*r["cpu_s"]/r["wall_s"],
        eligible=twin_rate.acceptable(g),projection=digest(r),tape=r["tape"]["sha256"],
        revision=evidence["revision"],files_sha256=sha(json.dumps(files,sort_keys=True).encode()))


def tier(rows,n):
    require(0<=n<len(twin_rate.STEPS) and len(rows)==4)
    require([r["ratio"] for r in rows]==RATIOS[4*n:4*n+4] and
            len({(r["files_sha256"],r["projection"]) for r in rows})==1)
    a,b,c,d = rows
    forward = a["wall_s"]/b["wall_s"]
    reverse = d["wall_s"]/c["wall_s"]
    def rate(k):
        return (a[k]+d[k])/(b[k]+c[k])
    full,work = rate("elapsed_s"),rate("wall_s")
    return dict(ratios=list(twin_rate.STEPS[n]),forward=forward,reverse=reverse,
                work=work,full=full,cpu=rate("cpu_s"),eligible=all(r["eligible"] for r in rows)
                and min(forward,reverse)>1. and min(work,full)>=1.1)


def report():
    folders = {}
    for folder in twin.BASE.glob("stride*-*"):
        require(folder.resolve()==folder and re.fullmatch("stride[0-9]+-[0-9a-f]{32}",folder.name))
        i = index(folder.name.split("-")[0])
        require(i not in folders)
        folders[i] = folder
    require(sorted(folders)==list(range(len(folders))))
    rows,tiers,interruption = [],[],None
    advance = True
    for i in range(len(folders)):
        require(advance)
        folder = folders[i]
        if not (folder/"end.json").exists():
            interruption,advance = overlap.interval(folder),False
            require(not interruption["complete"])
            continue
        row = checked(folder,i)
        if rows:
            require(rows[0]["files_sha256"]==row["files_sha256"] and rows[0]["projection"]==row["projection"])
        rows.append(row)
        advance = row["eligible"]
        if len(rows)%4==0:
            tiers.append(tier(rows[-4:],i//4))
            advance = tiers[-1]["eligible"]
    wall = sum(r["elapsed_s"] for r in rows)
    if interruption:
        wall += interruption["end"]-interruption["start"]
    return dict(batch=BATCH,rows=rows,tiers=tiers,interrupted=interruption,
                advance=advance and len(rows)<len(RATIOS),additional_task_rows=0,
                metered_s=wall,completed_per_hour=3600*len(rows)/wall if wall else None)


def launch(name):
    i = index(name)
    current = report()
    require(current["advance"] and len(current["rows"])==i,"Timing ladder is closed or out of order")
    proof = join.sources(FILES)
    if i:
        require(current["rows"][0]["files_sha256"]==sha(json.dumps(proof["files"],sort_keys=True).encode()))
    class Watch(twin_rate.Watch):
        ratio = float(RATIOS[i])
    with patch.object(twin,"Meter",Watch):
        join.launch(name,"cx.stride",480.)


if __name__=="__main__":
    key, = sys.argv[1:]
    if key=="report":
        print(json.dumps(report(),sort_keys=True,indent=2,allow_nan=False))
    elif "-" not in key:
        launch(key)
    else:
        join.execute(key,BATCH,index,timed,"cx.stride")
