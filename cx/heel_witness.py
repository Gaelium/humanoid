"""One changed machine, one known at-risk bar angle. No substitute after a refusal."""
import json
import os
from pathlib import Path
import re
import sys
import tempfile
from unittest.mock import patch

import mujoco as mj
import numpy as np

from . import bar_transfer as bar, combine, contact_span as span, heel, join, replay, twin, twin_read
from .co_run import require
from .co_report import read
from .feed import save
from .reference import ROOT,sha

BATCH = "cxheel02"
NAME = "heelbar"
PRIOR = "0a94ee248b7b6a6b8742ed38b41add41f25a0ce7dd97806de2d5b05760b89e81"
ORDER_RECEIPT = "7975a852ea1757ef57e071612a56974dc5226346d3921ecbdbf254da04d112e2"
READBACKS = {
    0:"223e354f35c1513ee06ec8008677b6b7861067e95534b8e507e95bd2e2ebf7f4",
    6:"f0e898f655122b8b7781c400b8ec2ba84f33c90766921f1a8c5400f9d6a998b0",
    7:"2e25cd05ce05af87d52acb39f090c9dc3cbee3cc6602f7bdc662072960a2a413",
}
FILES = tuple(dict.fromkeys(("heel_witness.py","HEEL_WITNESS.md",*bar.FILES,*heel.FILES)))


def eligible(records):
    require(len(records)==len(heel.ORDER)==3)
    for i,d in zip(heel.ORDER,records,strict=True):
        require(d["index"]==i and d["name"]==f"heel{i}" and d["batch"]==heel.BATCH and
                d["case"]==list(join.CASES[i]) and not d["human_interventions"] and
                d["guard"]["schedule"]=="isolated-1:7" and -42.2<d["change"]["delta_g"]<-42.)
    return all(r["contrast"]["success_on_A"] and r["contrast"]["arm"]=="a" and
               r["values"]["ran"] and r["values"]["strict"] and not r["values"]["events"] and
               not r["values"]["contact"] for r in records)


def predecessors():
    receipts,records = {},[]
    for i in heel.ORDER:
        buf = read(ROOT/f"cx/results/cxheel01_{i}.json")
        require(sha(buf)==READBACKS[i])
        record = json.loads(buf)
        folder, = twin.BASE.glob(f"heel{i}-*")
        guard,new = twin_read.measured(folder)
        require(record==json.loads(json.dumps(dict(**new,guard=guard),allow_nan=False)))
        require(record["observation"]==sha(read(folder/"observation.json")))
        records.append(record)
        receipts[str(i)] = sha(buf)
    require(eligible(records),"A previous heel action already vetoes advancement")
    return receipts


def historical_order(earlier):
    """Check the closed run against its own boot. Never issue a live GPU approval."""
    from . import gpu_usage, thermal_epoch
    evidence_dir = ROOT/"cx/results"
    receipt = read(evidence_dir/"cxplace02_order.json")
    require(sha(receipt)==ORDER_RECEIPT and receipt==read(bar.APPROVAL))
    cert = json.loads(receipt)
    key = cert["key"]
    require(key==earlier["device"] and cert["comparison"]==bar.DIGEST
            and cert["old_result"]==bar.ORDER_HASH)
    root = thermal_epoch.BASE/key
    start = json.loads(read(root/"start.json"))
    end = json.loads(read(root/"end.json"))
    series = thermal_epoch.BASE/earlier["guard"]["session"]
    original = json.loads(read(series/"start.json"))["qualification"]
    require(all(start["proof"][k]==original[k] for k in ("boot_sha256","counters"))
            and end["counters"]==original["counters"] and end["stop"]<earlier["started"]
            and all(start["files"][k]==sha(read(ROOT/"cx"/k)) for k in bar.order.FILES))
    raw = read(root/"result.json")
    old = read(thermal_epoch.BASE/cert["original"]/"result.json")
    require(sha(raw)==cert["result"] and raw==read(evidence_dir/"cxplace02_order_result.json")
            and sha(old)==bar.ORDER_HASH and old==read(evidence_dir/"cxorder01.json"))
    fresh,prior = json.loads(raw),json.loads(old)
    usage = gpu_usage.measure(key)
    inputs,digest = bar.order.fixture()
    screen = fresh["work"]
    require(usage==json.loads(read(evidence_dir/"cxplace02_order_usage.json"))
            and fresh["policy"]==prior["policy"] and fresh["task"]==prior["task"]=="order"
            and screen["steps"]==usage["steps"] and screen["control"]==digest
            and bar.ranking(screen)==bar.ranking(prior["work"])
            and sha(bar.ranking(screen))==cert["ranking"])
    for item,row in zip(inputs,screen["rows"],strict=True):
        path = bar.order.OUT/(item["name"]+".npz")
        require(sha(read(path))==item["sha256"] and item["name"]==row["name"]
                and item["labels"]==row["labels"] and row["agreement"] and row["repeat"]
                and row["check"]["passed"])
        with np.load(path,allow_pickle=False) as f:
            require(bar.order.permutation(f["ref_ranks"]).tolist()==row["order"])
    comparison = read(evidence_dir/"cxorder04_comparison.json")
    require(sha(comparison)==bar.DIGEST and comparison==read(bar.clearance.OUT/"comparison.json"))
    ref = json.loads(comparison)["rows"][-1]
    require(ref["name"]==inputs[-1]["name"]=="novel")
    decision = earlier["decision"]
    bar.exact(earlier["plans"][0],ref["plan"])
    bar.exact(decision["control"],ref["original"])
    require(decision["dispatch"]==ref["dispatch"] and decision["scan"]==ref["scan"]
            and decision["checks"]==ref["clearance"] and decision["triples"]==ref["verified_triples"])


def baseline():
    control = read(ROOT/"cx/results/cxplace02.json")
    require(sha(control)==PRIOR and mj.__version__=="3.3.7")
    base, = twin.BASE.glob("barplace-*")
    guard,motion = twin_read.measured(base)
    earlier = json.loads(control)
    require(earlier==dict(**motion,guard=guard,contact=earlier["contact"])
            and motion["source"]==bar.evidence() and motion["name"]==bar.NAME
            and motion["batch"]==bar.BATCH and motion["case"]==list(bar.order.NOVEL))
    historical_order(earlier)
    require(bar.frozen.activate()==motion["source"]["subset"] and bar.scene()[1]==motion["binding"])
    buf = read(base/"observation.json")
    record = json.loads(buf)
    require(sha(buf)==motion["observation"] and all(record[k]==motion[k] for k in ("decision","plans","tape"))
            and join.summarize(record["raw"],motion["binding"],motion["plans"],motion["tape"])==motion["values"])
    tape = replay.unpack(base,dict(tape=motion["tape"],duration=motion["values"]["seconds"]))
    with tempfile.NamedTemporaryFile(dir=ROOT/".local/cxcloth",suffix=".mjb") as f:
        f.write(tape["model"].tobytes())
        f.flush()
        model = mj.MjModel.from_binary_path(f.name)
    points,checks = span.observe(model,tape["qpos"])
    require(earlier["contact"]==dict(summary=span.summary(points),checks=checks,frames=len(tape["qpos"]),
            count=len(points),digest=sha(json.dumps(points,sort_keys=True,allow_nan=False).encode())))
    profile = earlier["contact"]["summary"]["profiles"]["64/64"]
    require(earlier["values"]["strict"] and not earlier["human_interventions"]
            and earlier["decision"]["command"]==earlier["plans"][0]["command"]==
                earlier["decision"]["control"]["command"] and profile["loss"]==136 and profile["opposed"]==137)
    obs = record["raw"]
    require(obs["notes"]["arm"]=="a")
    return earlier,obs["notes"]


def evidence():
    return dict(predecessors=predecessors(),prior=PRIOR,configuration=heel.evidence(),
                files={p:sha(read(ROOT/"cx"/p)) for p in FILES})


def build(prior):
    from fable import sight
    spec,original = bar.scene()
    room = spec["room_spec"]
    case = sight.inherited(spec,"S")
    old,original_model,_ = combine.inspect(case,room)
    require(original==old==prior["binding"])
    after,m,_ = combine.inspect(dict(case,variant=heel.VARIANT),room)
    require(after["machine"]!=old["machine"] and after["assets"]!=old["assets"] and
            all(after[k]==old[k] for k in ("scene","seed")))
    return spec,after,heel.describe(original_model,m),original_model


def contrast(prior,notes,values,raw,plans):
    selected = raw.get("notes") or {}
    return dict(heel.comparison(prior,plans,values,raw),old_grasp=notes.get("grasp"),
                unchanged_grasp=bool(selected.get("grasp") and selected["grasp"]==notes.get("grasp")))


def check_plan(plans,ident):
    require(all(p["machine"]==ident["machine"] and p["brief"]["variant"]==heel.VARIANT for p in plans))


def trial(folder,name):
    require(name==NAME)
    evidence_record = evidence()
    original,notes = baseline()
    from fable import g7
    with heel.installed():
        spec,ident,change,_ = build(original)
        raw,plans,tape = join.donor(spec,"i",ident,folder,name)
    check_plan(plans,ident)
    result = join.summarize(raw,ident,plans,tape)
    save(folder/"observation.json",g7.plain(dict(raw=raw,plans=plans,tape=tape)))
    if tape:
        replay.unpack(folder,dict(tape=tape,duration=result["seconds"]))
    return g7.plain(dict(source=evidence_record,binding=ident,case=bar.order.NOVEL,values=result,plans=plans,
                         tape=tape,observation=sha(read(folder/"observation.json")),change=change,
                         contrast=contrast(original,notes,result,raw,plans)))


def contacts(original,change,recording):
    with tempfile.NamedTemporaryFile(dir=ROOT/".local/cxcloth",suffix=".mjb") as f:
        f.write(recording["model"].tobytes())
        f.flush()
        model = mj.MjModel.from_binary_path(f.name)
    require(heel.describe(original,model)==change)
    # Original span indices are invariant under the two checked changes in heel size.
    indices = span.shapes(original)
    for g,(jaw,part,_) in indices.items():
        shortened = jaw.startswith("a") and part=="pad"
        expected = .052 if part=="pad" and not shortened else .032
        require(model.geom(jaw+part).id==g and model.geom_type[g]==original.geom_type[g] and
                model.geom_bodyid[g]==original.geom_bodyid[g] and
                abs(model.geom_size[g,1 if part=="nose" else 2]-expected)<1.e-12)
    def checked(m):
        require(m is model)
        return indices
    with patch.object(span,"shapes",checked):
        pts,stats = span.observe(model,recording["qpos"])
    return dict(summary=span.summary(pts),checks=stats,
                opposed_A=span.check_profile([p for p in pts if p["side"][0]=="a"],(64,64))["opposed"],
                digest=sha(json.dumps(pts,sort_keys=True,allow_nan=False).encode()))


def verify(folder):
    guard,result = twin_read.measured(folder)
    src = evidence()
    original,notes = baseline()
    with heel.installed():
        _,ident,change,before = build(original)
    raw = read(folder/"observation.json")
    obs = json.loads(raw)
    require(guard["name"]==result["name"]==NAME and guard["schedule"]=="isolated-1:7"
            and result["batch"]==BATCH and result["case"]==list(bar.order.NOVEL)
            and result["source"]==src and result["binding"]==ident and result["change"]==change
            and result["human_interventions"]==0 and sha(raw)==result["observation"] and
            all(result[k]==obs[k] for k in ("plans","tape")))
    plans,tape = obs["plans"],obs["tape"]
    check_plan(plans,ident)
    v = join.summarize(obs["raw"],ident,plans,tape)
    delta = contrast(original,notes,v,obs["raw"],plans)
    require(v==result["values"] and delta==result["contrast"])
    fresh = None
    if tape:
        fresh = contacts(before,change,replay.unpack(folder,dict(tape=tape,duration=v["seconds"])))
    return dict(**result,guard=guard,contact=fresh,
                supported=bool(delta["success_on_A"] and fresh and fresh["opposed_A"]>0))


if __name__=="__main__":
    from . import cool
    args = sys.argv[1:]
    if len(args)==1 and re.fullmatch(NAME+"-[a-f0-9]{32}",args[0]):
        def resolve(name):
            require(name==NAME)
        join.execute(args[0],BATCH,resolve,trial,"cx.heel_witness")
    else:
        require(os.sched_getaffinity(0)=={28} and os.getpriority(os.PRIO_PROCESS,0)==15
                and os.environ.get("CUDA_VISIBLE_DEVICES")=="" and Path(sys.prefix)==ROOT/".venv")
        if args in (["check"],["report"]):
            cool.MODULES += ("cx.heel_witness",)
            sys.argv[1:] = ["--light","cx.heel_witness","checked",*args]
            cool.main()
        elif args==["checked","check"]:
            evidence()
            prior,_ = baseline()
            with heel.installed():
                print("Signed witness",build(prior)[2]["delta_g"])
        else:
            require(args==["checked","report"])
            path, = twin.BASE.glob(NAME+"-*")
            print(json.dumps(verify(path),allow_nan=False,indent=2))
