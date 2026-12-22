"""Measure the original G9 contact points independently within each authenticated machine."""
from collections import Counter, defaultdict
import json
import os
from pathlib import Path
import sys
import tempfile

import mujoco as mj
import numpy as np

from . import contact_span as span, join_evidence, join_recovery, join_watch_read, replay, side_action, twin
from .co_report import read
from .co_run import JOBS, require
from .feed import save
from .reference import ROOT, sha

OUT = JOBS/"cxspan03"
NOMINAL = "8a11631797217ef3db180d2f5ffe9b50b5d753ad069de6e05d6aedfac58332f6"
PANELS = {"cxjoin01":"f06b96ef44ae64e52c8700d3b71beefea57d3bc5b7121b753054fd1665a45a5f",
          "cxjoin02":"b51c8b8f151325e91f2e85bdb27d1efe1156e7cf78ec7ed46aa2679f5d768390"}


def panels():
    for batch,digest in PANELS.items():
        raw = read(ROOT/f"cx/results/{batch}_integrated.json")
        require(sha(raw)==digest)
        doc = json.loads(raw)
        require(doc["complete"] and doc["batch"]==batch and doc["completed"]==doc["expected"])
        rows = sorted((r for r in doc["rows"] if r["code"]=="i"),key=lambda r:r["index"])
        if batch=="cxjoin01":
            require(len(rows)==8 and all(r["machine_sha256"]==NOMINAL for r in rows))
    return rows


def groups(rows):
    require(len(rows)==len(join_recovery.CASES)==13)
    conditions = []
    seen = defaultdict(set)
    for i,r in enumerate(rows):
        require(r["name"]==f"joinwatch{i}i" and r["index"]==i and r["code"]=="i"
                and r["case"]==list(join_recovery.CASES[i]))
        if i < len(join_recovery.ORIGINAL):
            group,digest,mu = "nominal",NOMINAL,.68
        else:
            proof = side_action.spec(r["name"])
            require(proof["plan"]==NOMINAL)
            group = "side_"+r["case"][0]
            digest,mu = proof["actual"]["machine"],proof["environment"]
        require(r["machine_sha256"]==digest)
        seen[group].add(digest)
        conditions.append((group,mu))
    require(set(seen)=={"nominal","side_cup","side_block"} and all(len(s)==1 for s in seen.values())
            and len(set.union(*seen.values()))==3)
    return conditions


def geometry(m,mu):
    for name in side_action.TRACK:
        require(np.array_equal(m.geom(name).friction,[mu,.002,.0001]))
    parts = {}
    for g,(side,part,_) in span.shapes(m).items():
        j = int(m.geom_bodyid[g])
        data = {k:getattr(m,"geom_"+k)[g].tolist() for k in
                ("type","pos","quat","size","friction","priority","condim","solref","solimp",
                 "margin","gap","contype","conaffinity")}
        data.update({k:getattr(m,"body_"+k)[j].tolist() for k in ("mass","inertia","ipos","iquat")})
        parts[side+part] = data
    return sha(json.dumps(parts,sort_keys=True,allow_nan=False).encode())


def totals(rows):
    counts = defaultdict(Counter)
    for r in rows:
        for hand,profiles in r["hands"].items():
            for profile,p in profiles.items():
                require(0 <= p["loss"] <= p["at_risk"] <= p["opposed"] <= r["frames"])
                label = "/".join((r["group"],r["case"][0],hand,profile))
                counts[label].update({k:p[k] for k in ("opposed","loss","at_risk","outside","uncertain")})
    return {key:dict(v) for key,v in counts.items()}


def analyze():
    rows = panels()
    conditions = groups(rows)
    require(OUT.resolve()==OUT and not OUT.exists())
    seen = set()
    results = []
    raw = {}
    for r,(group,mu) in zip(rows,conditions,strict=True):
        name = r["name"]
        end, = twin.BASE.glob(name+"-*/end.json")
        record = join_watch_read.verified(end.parent)
        require(json.loads(json.dumps(join_evidence.action(record,"watch")))==r)
        if group!="nominal":
            side_action.verify(name,record)
        require(r["tape_sha256"] and r["frames"]>0)
        arrays = replay.unpack(end.parent,dict(tape=record["tape"],duration=record["values"]["sim_s"]))
        with tempfile.NamedTemporaryFile(dir=JOBS,suffix=".mjb") as f:
            f.write(arrays["model"].tobytes())
            f.flush()
            model = mj.MjModel.from_binary_path(f.name)
        seen.add(geometry(model,mu))
        require(len(seen)==1 and len(arrays["qpos"])==r["frames"])
        pts,checks = span.observe(model,arrays["qpos"])
        hands = {h:span.summary([p for p in pts if p["side"][0]==h])["profiles"] for h in "ab"}
        full = span.summary(pts)
        results.append(dict(name=name,case=r["case"],group=group,mu=mu,machine=r["machine_sha256"],
                            tape=r["tape_sha256"],result=r["result_sha256"],frames=r["frames"],
                            strict=r["outcome"]["strict"],span=full,checks=checks,hands=hands))
        raw[name] = pts
    summary = totals(results)
    sources = {name:sha(read(ROOT/name)) for name in ("cx/recovery_span.py","cx/RECOVERY_SPAN.md",
               "cx/contact_span.py","cx/CONTACT_SPAN.md","cx/join_evidence.py","cx/side_action.py",
               "cx/join_watch_read.py","cx/replay.py","hardware/cx_cost/hand_fit.py")}
    OUT.mkdir(mode=0o700)
    for row in results:
        path = OUT/(row["name"]+".json")
        save(path,raw[row["name"]])
        row["points_sha256"] = sha(read(path))
    save(OUT/"summary.json",dict(batch=OUT.name,rows=results,sources=sources,panels=PANELS,
         mujoco=mj.__version__,fingers=seen.pop(),totals=summary,dynamics_steps=0,extra_task_rows=0))
    print(len(results),"recordings",sum(r["frames"] for r in results),"frames",sha(read(OUT/"summary.json")))


if __name__ == "__main__":
    from . import cool
    require(os.sched_getaffinity(0)=={28} and os.getpriority(os.PRIO_PROCESS,0)==15 and
            os.environ.get("CUDA_VISIBLE_DEVICES")=="" and Path(sys.prefix)==ROOT/".venv"
            and mj.__version__=="3.3.7")
    if sys.argv[1:]==["report"]:
        cool.MODULES += ("cx.recovery_span",)
        sys.argv[1:] = ["--light","cx.recovery_span","read"]
        cool.main()
    else:
        require(sys.argv[1:]==["read"])
        analyze()
