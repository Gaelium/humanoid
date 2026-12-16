"""cxreach02. Verify N against B and V on the remaining fixed refusal requests."""
import argparse
import json
import os
import resource
from uuid import uuid4

from . import evaluate, frozen, panel, plan_bench, reach_bench, reach_report
from .reference import ROOT, FABLE, git, sha
from .worker import compact, now, store

NAME = "cxreach02"
BASE = ROOT/".local/cxjobs"/NAME
FILES = (*reach_bench.FILES,"reach_report.py","reach_follow.py","REACH02.md","evaluate.py","frozen.py",
         "worker.py","reference.py","launch.py","studies.py","../cxsense/loads.py","../cxsense/tape.py")


def binding():
    if BASE.resolve()!=BASE or os.environ.get("CUDA_VISIBLE_DEVICES")!="" or len(os.sched_getaffinity(0))!=1:
        raise RuntimeError("Require a supervised native worker and local directory")
    subset = frozen.activate()
    groups,ref = evaluate.read_panel(BASE.parent,"cxplan01",True,subset)
    recorded = plan_bench.compare(groups,None,{},False)
    first = ROOT/"cx/results/cxreach01.json"
    pilot = reach_report.read(first)
    jobs,n = panel.jobs("cxplan01")
    chosen = {j.case["seed"]:j for j in jobs[n:] if j.variant=="V"}
    if (tuple(chosen)!=panel.PLAN[9:] or len(chosen)!=5 or ref["workers"]!=[1] or recorded["changed"]
            or not pilot["valid"] or not pilot["advance"]["N"] or pilot["prefer_gpu"]
            or any(p["historical"]!="path" for p in recorded["pairs"][9:])):
        raise ValueError("No verified five-case continuation")
    controls = {k:{r["seed"]:r for r in rows} for k,rows in groups.items()}
    src = reach_bench.identity(subset,chosen,report=True)
    files = {}
    for name in FILES:
        path = (ROOT/"cx"/name).resolve()
        key = str(path.relative_to(ROOT))
        raw = path.read_bytes()
        if raw!=git("show","HEAD:"+key):
            raise ValueError("Uncommitted experimental source")
        files[key] = sha(raw)
    original = reach_report.read(reach_bench.OUT/"manifest.json")
    if original["files"]!=src["files"] or original["subset"]!=subset or pilot["fable"]!=FABLE:
        raise ValueError("Changed method or original controller")
    src.update(batch=NAME,order=list(chosen),files=files,prior_sha256=sha(first.read_bytes()),
               controls=ref["completed_sha256"],manifest=ref["manifest"]["revision"])
    return chosen,controls,json.loads(compact(src))


def check(seed,controls,row):
    b,v = (controls[k][seed] for k in "BV")
    mismatch = {"B":reach_report.changed(b,row,False),"V":reach_report.changed(v,row)}
    if not reach_report.row_check(row,"N",seed) or any(mismatch.values()):
        raise ValueError(f"Method discrepancy {seed} {mismatch}")
    def pair(r):
        return {k:r[k] for k in ("cpu","wall","planned","program","checks","calls")}
    return dict(seed=seed,task=b["task"],tried=row["search"]["tried"],B=pair(b),V=pair(v),N=pair(row),
                screening=row["screening"],audit=row["audit"])


def report(spec,entries,starts):
    if len(entries)!=5 or [p["seed"] for p in entries]!=spec["order"]:
        raise ValueError("Incomplete grouped screen")
    comparison = {}
    for key in "BV":
        pairs = [dict(task=e["task"],B=e[key],V=e["N"]) for e in entries]
        comparison[key] = {clock:dict(**plan_bench.ratio(pairs,clock),slower=[
            e["seed"] for e in entries if e["N"][clock]>e[key][clock]]) for clock in ("cpu","wall")}
    v = comparison["V"]
    eligible = v["cpu"]["variant"]<=.95*v["cpu"]["base"] and v["wall"]["speedup"]>=1.
    return dict(manifest=spec,matched=len(entries),starts=starts,comparison=comparison,advance=eligible,
                over_120_s=[p["seed"] for p in entries if p["N"]["wall"]>120.],rows=entries)


def session(operation):
    jobs,controls,spec = binding()
    path = BASE/"manifest.json"
    if operation=="run":
        BASE.mkdir()
        store(path,spec)
    if reach_report.read(path)!=spec:
        raise ValueError("Changed evidence or source")
    found = {int(p.stem.split("-")[1]) for p in BASE.glob("row-*.json")}
    if (found!=set(list(jobs)[:len(found)]) or
            (operation=="resume" and len(found)==len(jobs)) or
            (operation=="report" and len(found)!=len(jobs))):
        raise ValueError("Invalid continuation or incomplete measurement")
    results = []
    for seed,job in jobs.items():
        rowfile = BASE/f"row-{seed}.json"
        if seed not in found:
            attempt = uuid4().hex
            marker = dict(seed=seed,started=now(),attempt=attempt,revision=git("rev-parse","HEAD").decode().strip())
            store(BASE/f"start-{seed}-{attempt}.json",marker)
            item = reach_bench.trial(job,"N",None)
            store(rowfile,dict(**marker,result=item,peak_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                               finished=now()))
        rec = reach_report.read(rowfile)
        mark = reach_report.read(BASE/f"start-{seed}-{rec['attempt']}.json")
        if (not all(rec[k]==mark[k] for k in ("seed","attempt","revision","started"))
                or rec["seed"]!=seed or rec["finished"]<=rec["started"] or rec["peak_kib"]<=0):
            raise ValueError("Interrupted or inconsistent job")
        result = check(seed,controls,rec["result"])
        results.append(dict(**result,sha256=sha(rowfile.read_bytes()),peak_kib=rec["peak_kib"],
                            revision=rec["revision"]))
        if operation!="report":
            print(seed,result["task"],round(result["N"]["cpu"],3),round(result["N"]["wall"],3),flush=True)
    if operation=="report":
        print(json.dumps(report(spec,results,len(list(BASE.glob("start-*.json")))),
                         indent=2,sort_keys=True,allow_nan=False))


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation",choices=("run","resume","report"))
    session(parser.parse_args().operation)
