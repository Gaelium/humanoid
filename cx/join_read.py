"""Authenticate tapes, physical identity and the paired effects in cxjoin01."""
from itertools import product
import json
import re
import sys

from . import join,twin
from .co_report import read
from .co_run import require,sha
from .reference import CHECKPOINT,FABLE,git
from .twin_read import measured


def verified(folder):
    from . import replay
    guard,d = measured(folder)
    case,code = join.job(guard["name"])
    require(d["batch"]==join.BATCH and d["name"]==guard["name"] and d["index"]==case and
            d["code"]==code and d["case"]==list(join.CASES[case]) and d["human_interventions"]==0 and
            d["source"]["fable"]==FABLE and d["source"]["checkpoint"]==CHECKPOINT and
            0.<d["cpu_s"]<=d["wall_s"]<=guard["elapsed_s"])
    raw = read(folder/"observation.json")
    require(sha(raw)==d["observation"])
    r = json.loads(raw)
    require(r["plans"]==d["plans"] and r["tape"]==d["tape"])
    out = join.summarize(r["raw"],d["binding"],d["plans"],d["tape"])
    require(out==d["values"])
    if d["tape"]:
        replay.unpack(folder,dict(tape=d["tape"],duration=out["seconds"]))
    if case==0 and code=="i":
        first = json.loads(read(join.ROOT/"cx/results/cxjoin01_start.json"))
        require(d["tape"] and all(d["tape"][k]==v for k,v in first["tape"].items()),
                "Compare failed take before accepting a new score")
    return dict(**d,guard=guard)


def match(a,b):
    require(a["index"]==b["index"] and a["case"]==b["case"])
    for key in ("scene","seed"):
        require(a["binding"][key]==b["binding"][key])
    if join.MACHINES.get(a["code"])==join.MACHINES.get(b["code"]):
        require(a["binding"]==b["binding"] and a["values"]["image"]==b["values"]["image"],
                "Conditions differ for one physical machine")


def commands(a,b):
    match(a,b)
    require({a["code"],b["code"]}=={"u","i"})
    def projection(r):
        keys = ("input_sha256","brief","command","calls","candidates","force_N","gap_m","screen_mm","duration")
        return ([{k:t.get(k) for k in keys} for t in r["plans"]],
                {k:v for k,v in r["values"].items() if k not in ("plan_cpu_s","plan_wall_s")})
    return projection(a)==projection(b)


def contrast(rows,a,b,n):
    from .stats import paired
    import numpy as np
    keys = [j for j in range(n) if (j,a) in rows and (j,b) in rows]
    if not keys:
        return dict(n=0,expected=n)
    for i in keys:
        match(rows[i,a],rows[i,b])
    def scores(code,field):
        return [rows[j,code]["values"][field] for j in keys]
    result = {k:paired(scores(a,k),scores(b,k)) for k in ("credit","strict","contact","ran")}
    if len(keys)==n:
        d = np.array(scores(b,"strict"),int)-np.array(scores(a,"strict"),int)
        layouts = d.reshape(n//2,2).mean(axis=1)
        means = [np.mean(p) for p in product(layouts,repeat=n//2)]
        result["layout95"] = np.quantile(means,[.025,.975]).tolist()
        result["gain_cases"] = [i for i,x in enumerate(d) if x>0]
        result["loss_cases"] = [i for i,x in enumerate(d) if x<0]
    return dict(**result,n=len(keys),expected=n,keys=keys)


def panel(items):
    rows = {}
    for r in items:
        key = (r["index"],r["code"])
        require(key not in rows,"Duplicate completed comparison")
        rows[key] = r
    effects = {a+b:contrast(rows,a,b,n) for a,b,n in
               (("k","i",8),("s","i",8),("k","s",8),("s","u",4),("u","i",4),("i","m",4),("m","f",4))}
    agreement = {str(j):commands(rows[j,"u"],rows[j,"i"]) for j in range(4)
                 if (j,"u") in rows and (j,"i") in rows}
    return dict(batch=join.BATCH,n=len(rows),expected=36,complete=len(rows)==36,
                effects=effects,same_commands=agreement,rows=list(items))


def read_all():
    items = []
    for p in sorted(twin.BASE.glob("join*-*/end.json")):
        if re.fullmatch("join[0-7][ksiumf]-[0-9a-f]{32}",p.parent.name):
            items.append(verified(p.parent))
    for revision in {d["source"]["revision"] for d in items}:
        require(re.fullmatch("[0-9a-f]{40}",revision))
        hashes = {p:sha(git("show",revision+":"+p)) for p in join.FILES}
        require(all(d["source"]["files"]==hashes for d in items if d["source"]["revision"]==revision))
    return panel(items)


if __name__=="__main__":
    if len(sys.argv)==2:
        key, = sys.argv[1:]
        require(re.fullmatch("join[0-7][ksiumf]-[0-9a-f]{32}",key))
        out = verified(twin.BASE/key)
    else:
        require(len(sys.argv)==1)
        out = read_all()
    print(json.dumps(out,sort_keys=True,indent=2,allow_nan=False))
