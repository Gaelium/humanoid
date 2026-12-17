"""Optional known-world G7 stop before a futile search. No image inference."""
from contextlib import contextmanager
import json
import re
import sys
import time
from unittest.mock import patch

from . import destination, twin
from .co_run import JOBS, ROOT, require, sha
from .feed import save
from .reference import FABLE

SOURCE = "45dfc08cb75b7cf4088963e4af3c900fb7bd2c6667a808d2a1e3d419e424e001"
KEY = "goalgate"


def check(skill):
    """For exact G7 input only. Unsupported models have no sufficient witness."""
    if skill is None or skill.room["item"] not in ("bowl","plate","mug") or not skill.room["clutter"]:
        return None
    w = skill.w
    try:
        return destination.geometry(w.m,w.v,skill.room)
    except (KeyError,RuntimeError):
        return None


@contextmanager
def known_world(module):
    """Scope this intervention to a single process and unaltered G7 skill."""
    base = module.skill_for
    observations = []
    def factory(*args,**kwargs):
        skill = base(*args,**kwargs)
        start = time.process_time_ns()
        cert = check(skill)
        observations.append(dict(evidence=cert,cpu_ns=time.process_time_ns()-start))
        if cert and cert["blocked"]:
            skill.plan = lambda: None
        return skill
    with patch.object(module,"skill_for",factory):
        yield observations


def controls():
    raw = (ROOT/"cx/results/cxgoal01.json").read_bytes()
    require(sha(raw)==SOURCE)
    return json.loads(raw)["rows"]


def trial(job,ref,observed):
    from . import rooms
    from fable import g7
    old = ref["ledger"][job.variant]
    file = JOBS/"cxrooms02/completed"/(job.key+".json")
    raw = file.read_bytes()
    require(file.resolve()==file and sha(raw)==old["source"])
    baseline, = json.loads(raw)["rows"]
    require(job.case["cell"]==ref["cell"] and job.case["task"]==ref["task"])
    start = time.process_time()
    if ref["blocked"]:
        # Call the original entry point. If the gate misses, ordinary search runs.
        row, = rooms.trial(job,"cxrooms02")
        require(all(row[k]==baseline[k] for k in ("room","seed","preflight_assets","reset_sha256",
                "executed","events","credited","mode","valid","variant","stage")))
        require(row["events"]==["refused"] and row["valid"] and row["checks"]==row["candidates"]==0)
        data = dict(early=True,checks=row["checks"],plan_s=row["plan_s"],events=row["events"],
                    cpu_s=time.process_time()-start)
    else:
        # Separately check for false vetoes on successful controls. No motion replay here.
        with rooms.installed(job.case) as rec:
            opts = {"variant":"flatmixed"} if job.variant=="D" else {}
            skill = g7.skill_for(dict(job.case,mode="M",**opts),rec["scene"],{})
            require(getattr(skill.plan,"__self__",None) is skill)
            require(sha(skill.w.xml.encode())==baseline["preflight_assets"] and baseline["credited"])
        data = dict(early=False,checks=None,plan_s=None,events=None,cpu_s=None)
    require(len(observed)==1)
    proof = observed.pop()
    evidence = proof["evidence"]
    if ref["neighbors"]:
        require(evidence and all(evidence[k]==ref[k] for k in ("neighbors","target_mm","blocked")))
    else:
        require(evidence is None and not ref["blocked"])
    return dict(job=job.key,control=old["source"],previous_checks=old["checks"],
                previous_plan_s=old["plan_s"],previous_cpu_s=old["cpu_s"],gate_ns=proof["cpu_ns"],**data)


def run(folder):
    twin.prepare(folder,KEY)
    from . import rooms,frozen
    import mujoco
    require(mujoco.__version__=="3.3.7")
    subset = frozen.activate()
    from fable import g7
    jobs = {j.key:j for j in rooms.schedule()[0]}
    with known_world(g7) as observed:
        rows = [trial(jobs[k+ref["job"][1:]],ref,observed) for ref in controls() for k in "BD"]
    files = {p:sha((ROOT/"cx"/p).read_bytes()) for p in
             ("goal_gate.py","goal_gate.sh","GOAL_GATE.md","destination.py","rooms.py","dynamics.py")}
    save(folder/"result.json",dict(batch="cxgoal02",name=KEY,control=SOURCE,files=files,
         fable=FABLE,subset=subset,rows=rows,additional_task_rows=0))


def report(folder):
    from .twin_read import measured
    guard,result = measured(folder)
    require(guard["name"]==result["name"]==KEY and result["control"]==SOURCE and result["fable"]==FABLE)
    rows = result["rows"]
    refs = [(k+ref["job"][1:],ref["ledger"][k]["source"],ref["blocked"]) for ref in controls() for k in "BD"]
    require([(r["job"],r["control"],r["early"]) for r in rows]==refs)
    stopped = [r for r in rows if r["early"]]
    require(len(stopped)==6 and all(r["checks"]==0 and r["events"]==["refused"] for r in stopped))
    totals = {k:sum(r[k] for r in stopped) for k in
              ("previous_checks","previous_plan_s","previous_cpu_s","checks","plan_s","cpu_s")}
    return dict(**result,guard=guard,stopped=totals,gate_cpu_ms=sum(r["gate_ns"] for r in rows)/1e6)


if __name__=="__main__":
    key = sys.argv[1]
    require(len(sys.argv)==(3 if key=="report" else 2))
    if key==KEY:
        with patch.dict(twin.TASKS,{KEY:("cx.goal_gate",200.)}):
            twin.launch(KEY)
    elif key=="report":
        require(re.fullmatch("goalgate-[a-f0-9]{32}",sys.argv[2]))
        print(json.dumps(report(twin.BASE/sys.argv[2]),indent=2,sort_keys=True,allow_nan=False))
    else:
        require(re.fullmatch("goalgate-[a-f0-9]{32}",key))
        run(twin.BASE/key)
