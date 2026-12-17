"""Compare completed joint recovery requests with both archives and independent endpoint scoring."""
from math import dist
import json
import re
from statistics import median
import sys

from . import join,join_recovery as study,twin
from .co_report import read
from .co_run import require,sha
from .reference import CHECKPOINT,FABLE,git,records
from .twin_read import measured


def historical(record,proofs):
    if record["index"]>=len(study.ORIGINAL) or record["code"] not in "ks":
        return
    k = record["code"]=="k"
    v = record["values"]
    t,p = record["case"]
    if k:
        source = git("show",CHECKPOINT+":evidence/recovery.csv")
        ref, = [d for d in records(source) if (d["task"],d["pulse"],d["policy"])==(t,p,"recover")]
        tests = dict(initial=record["binding"]["initial"]==ref["start"],post=record["scoring"]["post"]==ref["post"],
                     final=v["final"]==ref["final"],seconds=v["sim_s"]==float(ref["seconds"]))
    else:
        source = git("show",FABLE+":fable/evidence/fxrecover06.csv")
        ref, = [d for d in records(source) if (d["task"],d["kind"],d["policy_name"])==(t,p,"watch")]
        tests = dict(seconds=v["sim_s"]==float(ref["sim_s"]),looks=v["looks"]==int(ref["looks"]),
                     placed=v["placed"]==bool(int(ref["placed"])))
    tests.update(credit=v["raw"]==bool(int(ref["accepted" if k else "strict"])))
    proofs.update(run=ref["run"],digest=sha(source),tests=tests,agree=all(tests.values()))


def verified(folder):
    from . import replay
    guard,d = measured(folder)
    i,code = study.job(guard["name"])
    require(d["batch"]==study.BATCH and d["name"]==guard["name"] and d["index"]==i and
            d["code"]==code and d["case"]==list(study.CASES[i]) and d["human_interventions"]==0 and
            d["source"]["fable"]==FABLE and d["source"]["checkpoint"]==CHECKPOINT and
            0.<d["cpu_s"]<=d["wall_s"]<=guard["elapsed_s"])
    data = read(folder/"observation.json")
    require(sha(data)==d["observation"])
    r = json.loads(data)
    require(all(r[k]==d[k] for k in ("tape","plans","scoring","pre_motion")))
    out = study.summarize(r["raw"],code,d["binding"],r["scoring"],r["plans"],d["case"])
    require(out==d["values"])
    replay.unpack(folder,dict(tape=d["tape"],duration=out["sim_s"]))
    archive = {}
    historical(d,archive)
    return dict(**d,guard=guard,archive=archive)


def match(a,b):
    require(a["index"]==b["index"] and a["case"]==b["case"])
    require(all(a["binding"][k]==b["binding"][k] for k in ("scene","seed","source_room")))
    require(a["scoring"]["push"]==b["scoring"]["push"])
    equal = a["binding"]==b["binding"]
    same_frame = a["values"]["image"]==b["values"]["image"]
    post = a["scoring"]["post"]==b["scoring"]["post"]
    same = join.MACHINES.get(a["code"])==join.MACHINES.get(b["code"])
    shift = dist(a["scoring"]["target_mm"],b["scoring"]["target_mm"])
    return dict(matched=not same or (equal and same_frame and post and shift==0.),
                original_geometry=same,reset=equal,frame=same_frame,post=post,target_shift_mm=shift)


def numerical(d):
    keys = ("input_sha256","brief","command","calls","candidates","force_N","gap_m","screen_mm","duration")
    plans = [{k:p.get(k) for k in keys} for p in d["plans"]]
    decision = {k:v for k,v in d["values"].items() if not k.startswith("plan_")}
    return plans,decision,d["pre_motion"]


def effect(rows,keys,a,b):
    from .stats import paired
    available = [i for i in keys if (i,a) in rows and (i,b) in rows]
    conformity = {str(j):match(rows[j,a],rows[j,b]) for j in available}
    result = dict(n=len(available),expected=len(keys),eligible=all(d["matched"] for d in conformity.values()),
                  matches=conformity)
    if not available or not result["eligible"]:
        return result
    def scores(code,field):
        return [rows[j,code]["values"][field] for j in available]
    result.update({k:paired(scores(a,k),scores(b,k)) for k in ("raw","strict","placed","contact")})
    moved = [j for j in available if study.CASES[j][1]!="still"]
    if moved:
        result["disturbed_time_s"] = {c:median(rows[j,c]["values"]["sim_s"] for j in moved) for c in (a,b)}
    if a+b in ("sv","ri"):
        result["exact"] = {str(j):numerical(rows[j,a])==numerical(rows[j,b]) for j in available}
    return result


def panel(items):
    rows = {}
    for d in items:
        key = d["index"],d["code"]
        require(key not in rows)
        rows[key] = d
    def comparisons(keys):
        return {a+b:effect(rows,keys,a,b) for a,b in ("ks","ki","si")}
    return dict(batch=study.BATCH,n=len(rows),expected=55,complete=len(rows)==55,
        nominal=comparisons(range(9)),side=comparisons(range(9,13)),
        components={a+b:effect(rows,study.EXTRA,a,b) for a,b in ("sv","ri","sr","vi","im","mf")},
        rows=items)


def read_all():
    items = [verified(p.parent) for p in sorted(twin.BASE.glob("joinwatch*-*/end.json"))]
    for rev in {r["source"]["revision"] for r in items}:
        require(re.fullmatch("[0-9a-f]{40}",rev))
        expected = {p:sha(git("show",rev+":"+p)) for p in study.FILES}
        require(all(r["source"]["files"]==expected for r in items if r["source"]["revision"]==rev))
    return panel(items)


if __name__=="__main__":
    if len(sys.argv)==2:
        key, = sys.argv[1:]
        require(re.fullmatch("joinwatch[0-9]{1,2}[ksivrmf]-[a-f0-9]{32}",key))
        out = verified(twin.BASE/key)
    else:
        require(len(sys.argv)==1)
        out = read_all()
    print(json.dumps(out,indent=2,sort_keys=True,allow_nan=False))
