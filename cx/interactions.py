"""Within-machine controller gains and within-controller hardware changes."""
from functools import lru_cache
from itertools import product
import json
from math import dist
import re
import sys
from unittest.mock import patch

from . import join, join_recovery, join_read, join_watch_read, twin
from .co_report import read
from .co_run import require, sha
from .reference import CHECKPOINT, FABLE, git
from .twin_read import measured

BATCH = "cxjoin03"
EXTRA = {"view":(0,1,2,3),"watch":tuple(join_recovery.EXTRA)}
MACHINES = dict(join.MACHINES,x=join.MACHINES["m"],y=join.MACHINES["f"])
FILES = join_recovery.FILES+("cx/INTERACTIONS.md","cx/interactions.sh","cx/interactions.py")
PAIRS = ("ks","ki","km","kf","si","sm","sf","xm","yf","sx","xy","im","mf","sy","if")
FACTORS = {"original_to_flatmixed":"xmsi","flatmixed_to_forward":"yfxm","original_to_forward":"yfsi"}


def job(name):
    m = re.fullmatch("cross(view|watch)([0-9]|10)([xy])",name)
    require(m and int(m[2]) in EXTRA[m[1]],"Unknown interaction control")
    return m[1],int(m[2]),m[3]


def trial(folder,name):
    panel,idx,code = job(name)
    source = join.sources(FILES)
    module,prefix = (join,"join") if panel=="view" else (join_recovery,"joinwatch")
    # Select s and supply the same variant path used on m or f. Leave the
    # original s request, estimator, planner and controller definitions intact.
    with patch.dict(join.MACHINES,{"s":MACHINES[code]}):
        data = module.trial(folder,prefix+str(idx)+"s")
    require(data["code"]=="s" and data["index"]==idx)
    require(all(p["machine"]==data["binding"]["machine"] and not p["cache"] for p in data["plans"]))
    return dict(**data,comparison=source,control=code,panel=panel)


@lru_cache(None)
def files(rev):
    require(re.fullmatch("[0-9a-f]{40}",rev))
    return {p:sha(git("show",rev+":"+p)) for p in FILES}


def verified(folder):
    from . import replay
    g,d = measured(folder)
    panel,i,control = job(g["name"])
    source = d["comparison"]
    require(g["name"]==d["name"]==folder.name.split("-")[0] and d["batch"]==BATCH and
            d["index"]==i and d["control"]==control and d["panel"]==panel and d["code"]=="s"
            and d["human_interventions"]==0 and 0.<d["cpu_s"]<=d["wall_s"]<=g["elapsed_s"])
    require(source["files"]==files(source["revision"]) and d["source"]["revision"]==source["revision"]
            and d["source"]["fable"]==FABLE and d["source"]["checkpoint"]==CHECKPOINT)
    module = join if panel=="view" else join_recovery
    require(d["case"]==list(module.CASES[i]) and
            d["source"]["files"]=={f:source["files"][f] for f in module.FILES})
    raw = read(folder/"observation.json")
    obs = json.loads(raw)
    require(sha(raw)==d["observation"] and obs["tape"]==d["tape"] and obs["plans"]==d["plans"])
    require(all(p["machine"]==d["binding"]["machine"] and not p["cache"] for p in d["plans"]))
    if panel=="view":
        v = join.summarize(obs["raw"],d["binding"],d["plans"],d["tape"])
        seconds = v["seconds"]
    else:
        require(not d["pre_motion"] and obs["pre_motion"]==[] and obs["scoring"]==d["scoring"])
        v = join_recovery.summarize(obs["raw"],"s",d["binding"],d["scoring"],d["plans"],d["case"])
        seconds = v["sim_s"]
    require(v==d["values"] and (seconds>0)==bool(d["tape"]))
    if d["tape"]:
        replay.unpack(folder,dict(tape=d["tape"],duration=seconds))
    return dict(d,code=control,software="s",guard=g)


def match(panel,left,right):
    a,b = left["binding"],right["binding"]
    require(left["index"]==right["index"] and left["case"]==right["case"] and
            all(a[k]==b[k] for k in ("scene","seed")),"Different environment")
    same = MACHINES.get(left["code"])==MACHINES.get(right["code"])
    require((a["machine"]==b["machine"])==same and (a["assets"]==b["assets"])==same,
            "Physical variant was not applied consistently")
    frame = left["values"]["image"]==right["values"]["image"]
    if same:
        require(a==b and frame,"Within-machine observation changed")
    result = dict(same_body=same,same_image=frame)
    if panel=="watch":
        l,r = left["scoring"],right["scoring"]
        require(a["source_room"]==b["source_room"] and l["push"]==r["push"])
        shift = dist(l["target_mm"],r["target_mm"])
        if same:
            require(l["post"]==r["post"] and shift==0.,"Different post-wait state")
        result.update(target_shift_mm=shift,same_post=l["post"]==r["post"])
    return result


def linked(deltas):
    """Equal weight to each environment. Enumerate all paired environment draws."""
    import numpy as np
    require(len(deltas)==4 and all(x in (-2,-1,0,1,2) for x in deltas))
    means = [sum(deltas[i:i+2])/2 for i in (0,2)]
    draws = [sum(vals)/2 for vals in product(means,repeat=2)]
    return dict(cases=deltas,mean=sum(deltas)/4,by_environment=means,
                environment95=np.quantile(draws,[.025,.975]).tolist())


def safety(a,b):
    """Retain new alarms for review even when the score was already zero."""
    return dict(strict_loss=bool(a["strict"] and not b["strict"]),
                new_interference=bool(b["contact"] and not a["contact"]),
                new_silent=bool(b.get("silent") and not a.get("silent")),
                new_events=sorted(set(b["events"])-set(a["events"])))


def effect(panel,rows,pair):
    from .stats import paired
    a,b = pair
    indices = [i for i in EXTRA[panel] if (i,a) in rows and (i,b) in rows]
    check = {str(i):match(panel,rows[i,a],rows[i,b]) for i in indices}
    if len(indices)<4:
        return dict(n=len(indices),complete=False,conditions=check)
    def score(code):
        return [rows[i,code]["values"]["strict"] for i in indices]
    old,new = score(a),score(b)
    losses = {str(i):safety(rows[i,a]["values"],rows[i,b]["values"]) for i in indices}
    return dict(n=4,complete=True,conditions=check,strict=paired(old,new),
                linked=linked([int(y)-int(x) for x,y in zip(old,new)]),
                warnings={k:v for k,v in losses.items() if any(v.values())})


def analyze(panel,items):
    rows = {}
    for r in items:
        i,c = r["index"],r["code"]
        key = i,c
        if c not in "ksixmyf" or i not in EXTRA[panel]:
            continue
        require(key not in rows,"Duplicate interaction result")
        rows[key] = r
    pairs = {p:effect(panel,rows,p) for p in PAIRS}
    interactions = {}
    for contrast,keys in FACTORS.items():
        a,b = pairs[keys[:2]],pairs[keys[2:]]
        if a["complete"] and b["complete"]:
            x,y = a["linked"]["cases"],b["linked"]["cases"]
            interactions[contrast] = linked([i-j for i,j in zip(x,y)])
    return dict(n=len(rows),complete=len(rows)==28,indices=EXTRA[panel],pairs=pairs,
                interactions=interactions,rows=[rows[k] for k in sorted(rows)])


def candidates(summaries):
    """Only identify candidates for further simulation. New event types need review."""
    if set(summaries)!=set(EXTRA) or not all(r["complete"] for r in summaries.values()):
        return {}
    result = {}
    for c in "imf":
        required = ("k"+c,"s"+c)+(("i"+c,) if c!="i" else ())
        comparisons = {}
        for contrast in required:
            tests = [p["pairs"][contrast] for p in summaries.values()]
            clean = not any(e["warnings"] for e in tests)
            growth = any(e["strict"]["gains"]>0 for e in tests)
            comparisons[contrast] = dict(clean=clean,gain_on_one_panel=growth,pass_screen=clean and growth)
        result[c] = dict(comparisons=comparisons,
                         eligible_for_review=all(v["pass_screen"] for v in comparisons.values()))
    return result


def report():
    extras = [verified(p.parent) for p in sorted(twin.BASE.glob("cross*-*/end.json"))]
    summaries = {}
    for panel,module in (("view",join_read),("watch",join_watch_read)):
        parents = module.read_all()["rows"]
        summaries[panel] = analyze(panel,parents+[r for r in extras if r["panel"]==panel])
    return dict(batch=BATCH,additional_rows=len(extras),panels=summaries,candidates=candidates(summaries),
                complete=all(p["complete"] for p in summaries.values()))


if __name__=="__main__":
    key, = sys.argv[1:]
    if key=="report":
        print(json.dumps(report(),indent=2,sort_keys=True,allow_nan=False))
    elif key.startswith("read-"):
        name = key[5:]
        require(re.fullmatch("cross(view|watch)[0-9]{1,2}[xy]-[a-f0-9]{32}",name))
        print(json.dumps(verified(twin.BASE/name),indent=2,sort_keys=True,allow_nan=False))
    else:
        join.execute(key,BATCH,job,trial,"cx.interactions")
