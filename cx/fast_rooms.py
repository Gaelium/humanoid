"""cxfast01. Delayed dynamic verification of single-arm search acceleration."""
import argparse
from collections import Counter
from contextlib import contextmanager
from copy import copy
from dataclasses import asdict
import gc
import json
import os
import resource
import time
from unittest.mock import patch
from uuid import uuid4

import mujoco as mj
import numpy as np

from cxsense import loads, tape
from . import dynamics, evaluate, forward, frozen, motion, plan_bench, rooms
from .archive import require
from .reference import ROOT, FABLE, CHECKPOINT, git, sha
from .worker import compact, now, store

BATCH = "cxfast01"
BASE = ROOT/".local/cxjobs"/BATCH
PANEL = "cxrooms02"
REF = "449c76e3e596a05482d7fe3ed81cc1be0ef03b21"
TAGS = {"B":"V","D":"W"}
OMIT = {"batch","run","configuration","plan_s","sim_s"}
FILES = ("__init__.py","fast_rooms.py","FAST_ROOMS.md","archive.py","dynamics.py","evaluate.py",
         "forward.py","frozen.py","launch.py","motion.py","panel.py","plan_bench.py",
         "reference.py","rooms.py","stats.py","studies.py","worker.py","../cxbench/homes.py",
         "../cxsense/loads.py","../cxsense/tape.py")


def schedule():
    jobs, _ = rooms.schedule()
    selected = [j for j in jobs if j.variant in TAGS and j.case["task"] in plan_bench.FAMILIES]
    require(len(selected)==56 and len({j.key for j in selected})==56, "Invalid public selection")
    seen = Counter()
    result = {}
    for j in selected:
        key = TAGS[j.variant]+j.key[1:]
        seen[j.variant] += 1
        result[key] = (j,seen[j.variant]%2==1)
    require(seen=={"B":28,"D":28}, "Wrong machine counts")
    return result


def binding():
    require(BASE.resolve()==BASE and os.environ.get("CUDA_VISIBLE_DEVICES")=="" and
            len(os.sched_getaffinity(0))==1 and mj.__version__=="3.3.7", "Use the native guard")
    subset = frozen.activate()
    groups,summary = evaluate.read_panel(BASE.parent,PANEL,True,subset)
    hashes = {}
    result = rooms.compare(groups,None,hashes,False)
    expected = dict(**summary,checkpoint=CHECKPOINT,observations_sha256=hashes,**result)
    control = (ROOT/"cx/results/cxrooms02_full.json").read_bytes()
    plans = (ROOT/"cx/results/cxplan01_full.json").read_bytes()
    require(summary["workers"]==[1] and summary["manifest"]["revision"]==REF and
            json.loads(compact(expected))==json.loads(control) and
            plan_bench.assess(json.loads(plans)["pairs"],False)["eligible"],"Require qualified controls")
    require(not git("diff","--name-only",CHECKPOINT,"--","robot","scripts","scenes"),
            "Expected inherited physics")
    files = {}
    for relative in FILES:
        path = (ROOT/"cx"/relative).resolve()
        name = path.relative_to(ROOT).as_posix()
        content = path.read_bytes()
        require(content==git("show","HEAD:"+name), "Commit the registered sources first")
        if relative in ("motion.py","dynamics.py","rooms.py","forward.py","../cxbench/homes.py"):
            require(content==git("show",REF+":"+name),"Controller or fixture changed")
        files[name] = sha(content)
    chosen = schedule()
    old = {(tag,*rooms.unit(r)):r for tag in TAGS for r in groups[tag]}
    spec = dict(batch=BATCH,mujoco=mj.__version__,numpy=np.__version__,fable=FABLE,subset=subset,files=files,
                source=REF,control_sha256=sha(control),plans_sha256=sha(plans),order=list(chosen))
    return spec,chosen,old


@contextmanager
def instrument(g7, fast):
    """Keep one fresh planner per call. Hash the pre-execution command outside its timer."""
    from fable import skills
    original = g7.skill_for
    data = {}
    def create(case,room,options):
        if data:
            raise RuntimeError("Duplicate planner")
        t, cpu = time.perf_counter(),time.process_time()
        skill = original(case,room,options)
        available = type(skill) is skills.PickPlace and not skill.w.tied
        if fast and available:
            motion.accelerate(skill)
        run = skill.plan
        def plan():
            answer = run()
            data.update(cpu=time.process_time()-cpu,wall=time.perf_counter()-t,
                        available=available,case=case,skill=skill,program=copy(answer))
            return answer
        skill.plan = plan
        return skill
    with patch.object(g7,"skill_for",create):
        yield data
    skill,prog,case = (data.pop(k) for k in ("skill","program","case"))
    bind = dict(case=case,assets=sha(skill.w.xml.encode()))
    data.update(program=loads.command(prog,bind) if prog is not None else None,assets=bind["assets"],
                witnesses=sha(loads.encode(skill.witness)),rng=sha(loads.encode(skill.p.rng.bit_generator.state)),
                calls=int(skill.p.calls),checks=int(skill.w.checks),cache=dict(getattr(
                    getattr(skill,"static_checks",None),"stats",{})))
    require(data["calls"]==data["checks"]+data["cache"].get("point_hits",0)+
            data["cache"].get("checks_reused_in_lines",0), "Check count discrepancy")


def one(job, short, name):
    from fable import g7,execute
    gc.collect()
    t,cpu = time.perf_counter(),time.process_time()
    with rooms.installed(job.case) as fixture, forward.installed(), instrument(g7,not short) as timings:
        if short:
            opts = {"plan_only":True}
            if job.variant=="D":
                opts["variant"] = "flatmixed"
            row, = g7.attempt((job.case, list(job.modes), opts, BATCH+"-timing"))
            require("error" not in row and row["room"]==fixture["scene_sha256"],"Planning control failed")
            timing_row = dict(room=row["room"],plan_s=row["plan_s"],search=row["search"],checks=row["checks"])
        else:
            with tape.record(execute,BASE/"tapes",name) as films:
                row, = dynamics.g7_trial(job,BATCH)
            row.update(public_block=fixture["block"],scene_hash=fixture["scene_sha256"],
                       layout=fixture["scene"]["layout"])
            require(row["room"]==row["scene_hash"] and len(films)==int(row["executed"]),"Tape coverage")
            timing_row = row
    return dict(timing=timings,record=timing_row,tape=None if short or not films else films[0],
                cpu_s=time.process_time()-cpu,wall_s=time.perf_counter()-t,
                peak_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)


def observe(job, first, name):
    pair = {}
    for control in (first,not first):
        pair["reference" if control else "candidate"] = one(job,control,name)
    return pair


def different(a,b,skip=()):
    """Byte-level JSON comparison, distinguishing a missing field from an explicit null."""
    return sorted(k for k in (set(a)|set(b))-set(skip)
                  if k not in a or k not in b or compact(a[k])!=compact(b[k]))


def validate_tape(row,record):
    if not row["executed"]:
        require(record is None,"Tape on refusal")
        return None
    require(record and record["fps"]==20, "Missing state tape")
    p = BASE/"tapes"/record["file"]
    require(p.resolve()==p and p.parent==BASE/"tapes" and p.suffix==".npz" and
            p.stat().st_size==record["size_bytes"] and sha(p.read_bytes())==record["sha256"],
            "Invalid tape")
    frames = int(np.ceil(row["duration"]*20.-1.e-8))
    with np.load(p,allow_pickle=False) as f:
        require(record["frames"]==frames and len(f["t"])==frames and
                np.allclose(f["t"],np.arange(frames)*.05,atol=1.e-8,rtol=0.) and
                all(len(f[k])==frames and np.isfinite(f[k]).all() for k in ("qpos","qvel","ctrl","item")),
                "Interrupted tape")
    return dict(frames=frames,sha256=record["sha256"])


def verify(key, job, original, item, subset):
    a,b = item["reference"],item["candidate"]
    old,row = a["record"],b["record"]
    record = dict(job=job.key,request=asdict(job),human_interventions=0,rows=[row],
                  **{k:b[k] for k in ("peak_kib","cpu_s","wall_s")})
    evaluate.audit_job(job,record,BATCH,subset)
    tape_info = validate_tape(row,b["tape"])
    issues = different(original,row,OMIT)
    control = different(a["timing"],b["timing"],("cpu","wall","checks","cache"))
    repeat = different({k:original[k] for k in ("room","search","checks")},old,("plan_s",))
    require(key==TAGS[job.variant]+job.key[1:] and all(x["timing"]["wall"]>0 and
            x["timing"]["cpu"]>0 for x in (a,b)), "Missing clock or key")
    return dict(key=key,task=row["task"],cell=row["cell"],tag=key[0],before=job.variant,
                available=b["timing"]["available"],differences=issues,control_diff=control,repeat_diff=repeat,
                original=original["plan_s"],current=row["plan_s"],reference=a["timing"],candidate=b["timing"],
                executed=int(row["executed"]),credited=int(row["credited"]),stage=row["stage"],events=row["events"],
                contact=bool(row.get("metrics",{}).get("interference")),tape=tape_info,
                program=row.get("path_sha256"),final=row.get("metrics",{}).get("final_sha256"),
                resume_revision=item["revision"],job_cpu_s=b["cpu_s"],job_wall_s=b["wall_s"],
                peak_kib=b["peak_kib"],reference_job_cpu_s=a["cpu_s"],reference_job_wall_s=a["wall_s"])


def summary(rows):
    def times(old,new):
        pairs = [dict(task=r["task"],B=dict(wall=old(r)),V=dict(wall=new(r))) for r in rows]
        inc = [r["key"] for r in rows if r["executed"] and new(r)-old(r)>1.]
        result = plan_bench.ratio(pairs,"wall")
        return dict(**result,regressions=[r["key"] for r in rows if new(r)>old(r)],over_1s=inc,
                    **{k:np.quantile([r[k]["wall"] for r in pairs],[.50,.95]).tolist() for k in "BV"})
    historical = times(lambda r:r["original"],lambda r:r["current"])
    current = times(lambda r:r["reference"]["wall"],lambda r:r["candidate"]["wall"])
    cpu = times(lambda r:r["reference"]["cpu"],lambda r:r["candidate"]["cpu"])
    waits = {k:current[k]-cpu[k] for k in ("base","variant")}
    flags = [r["key"] for r in rows if r["differences"] or r["control_diff"] or r["repeat_diff"]]
    eligible = len(rows)==28 and not flags and all(r["available"] for r in rows)
    return dict(n=len(rows),historical=historical,matched=current,matched_cpu=cpu,
                wall_minus_cpu_s=waits,changed=flags,
                advance=eligible and all(t["speedup"]>=1.10 and not t["over_1s"] for t in (historical,current)),
                over_120s=[r["key"] for r in rows if r["current"]>120.],
                executed=sum(r["executed"] for r in rows),credit=sum(r["credited"] for r in rows),
                contacts=sum(r["contact"] for r in rows),stages=Counter(r["stage"] for r in rows))


def session(args):
    spec,selected,old = binding()
    if args.operation=="run":
        BASE.mkdir()
        store(BASE/"manifest.json",spec)
    require(json.loads((BASE/"manifest.json").read_bytes())==spec,"Changed ledger")
    found = {p.stem[4:] for p in BASE.glob("row-*.json")}
    require(found==set(list(selected)[:len(found)]),"Incomplete result prefix")
    report = args.operation=="report"
    require((report and len(found) in (4,56)) or (not report and len(found)<56), "Unexpected panel length")
    rows = []
    for key,(job,first) in selected.items():
        target = BASE/("row-"+key+".json")
        if key not in found:
            if report or (args.limit and len(rows)-len(found)>=args.limit):
                break
            attempt = uuid4().hex
            mark = dict(start=now(),attempt=attempt,key=key,first=first,revision=git("rev-parse","HEAD").decode().strip())
            store(BASE/("start-"+attempt+".json"),mark)
            pair = observe(job,first,key)
            store(target,dict(**mark,**pair,stop=now()))
        data = target.read_bytes()
        item = json.loads(data)
        marker = json.loads((BASE/("start-"+item["attempt"]+".json")).read_bytes())
        require(item["key"]==key and item["first"]==first and item["start"]<=item["stop"]
                and all(item[k]==v for k,v in marker.items()),"Changed attempt")
        observation = verify(key,job,old[(job.variant,*rooms.unit(job.case))],item,spec["subset"])
        rows.append(dict(**observation,sha256=sha(data)))
        if not report and key not in found:
            print(key,len(rows),"/",len(selected),flush=True)
    if report:
        result = {t:summary([r for r in rows if r["tag"]==t]) for t in TAGS.values()}
        print(json.dumps(dict(manifest=spec,starts=len(list(BASE.glob("start-*.json"))),
                              methods=result,rows=rows,human_interventions=0),
                         sort_keys=True,allow_nan=False,indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation",choices=("run","resume","report"))
    parser.add_argument("--limit",type=int,default=0)
    args = parser.parse_args()
    if (args.operation=="run" and args.limit!=4) or args.limit<0 or (args.operation=="report" and args.limit):
        parser.error("Start with run --limit 4, then check report before resume")
    session(args)


if __name__=="__main__":
    main()
