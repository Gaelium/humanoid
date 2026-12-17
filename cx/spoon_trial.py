"""Delayed, matched spoon transfers with and without a release-heading prefix."""
from contextlib import contextmanager
import json
import re
import sys
from unittest.mock import patch

from . import join,twin,utensil
from .archive import classify
from .co_report import read
from .co_run import JOBS,require,sha

BATCH = "cxspoon01"
CELLS = ("both","same")
MACHINES = dict(b=None,d="flatmixed",f="cxforward",t="cxforward")
CONTROL = dict(b="B",d="D",f="J",t="J")
FILES = ("cx/utensil.py","cx/spoon_trial.py","cx/spoon_trial.sh","cx/UTENSIL.md",
         "cx/rooms.py","cx/dynamics.py","cx/fast_rooms.py","cx/forward.py","cx/motion.py",
         "cx/join.py","cx/archive.py","cx/frozen.py","cx/reference.py","cx/replay.py",
         "cxbench/homes.py","cxsense/tape.py","cxsense/loads.py")


def job(name):
    m = re.fullmatch("spoont([01])([bdft])",name)
    require(m is not None)
    return int(m[1]),m[2]


def controls(index):
    from . import rooms
    cell = CELLS[index]
    key = "-8374322817247443-"+cell
    case, = [j.case for j in rooms.schedule()[0] if j.key=="B"+key]
    require(case["task"]=="spoon")
    hashes,rows = {},{}
    for tag in rooms.METHODS:
        raw = read(JOBS/"cxrooms02/completed"/(tag+key+".json"))
        hashes[tag] = sha(raw)
        obs = json.loads(raw)
        row, = obs["rows"]
        require(row["valid"] and row["configuration"]==tag and row["scene_hash"]==row["room"]==
                rooms.fixture(case)["scene_sha256"] and row["mode"]=="E" and not obs["human_interventions"])
        classify(row,preflight=True)
        rows[tag] = row
    require([k for k,r in rows.items() if r["credited"]]==([] if index==0 else ["D"]))
    return case,rows,hashes


@contextmanager
def priority(g7,enabled):
    old = g7.skill_for
    data = {}
    def create(*args):
        skill = old(*args)
        if enabled:
            data.update(utensil.install(skill))
        return skill
    with patch.object(g7,"skill_for",create):
        yield data


def scores(r):
    contact = r["metrics"]["interference"] if r["executed"] else None
    ok = classify(r,preflight=True)["credited"]
    return dict(credit=ok,strict=bool(ok and not contact),executed=r["executed"],events=r["events"],
                contact=contact,checks=r.get("checks"),plan_s=r.get("plan_s"),duration=r.get("duration"),
                screen_mm=r.get("screen_mm"),notes=r.get("notes"))


def matched(r,baseline):
    require(all(r[k]==baseline[k] for k in ("room","seed","mode","cell","valid","task",
                                            "reset_sha256","preflight_assets","robot_overlap_mm")))
    if r["executed"]:
        require(r["metrics"]["initial_sha256"]==r["reset_sha256"] and bool(r["events"])!=bool(r["passed"]))


def trial(folder,name):
    import mujoco
    from . import rooms,forward,fast_rooms,dynamics,frozen,replay
    from cxsense import tape
    require(mujoco.__version__=="3.3.7")
    source = join.sources(FILES)
    subset = frozen.activate()
    from fable import g7,execute
    index,code = job(name)
    case,rows,hashes = controls(index)
    machine = MACHINES[code]
    options = {"variant":machine} if machine else {}
    with rooms.installed(case),forward.installed(),priority(g7,code!="f") as order:
        preflight = dynamics.preflight(case,machine)
        with fast_rooms.instrument(g7,True) as timing,tape.record(execute,folder/"tapes",name) as films:
            row, = g7.attempt((case,["E"],options,BATCH+"-"+code))
    if "error" in row:
        raise RuntimeError(row["error"])
    require(row["room"]==preflight["room"] and timing["assets"]==preflight["preflight_assets"]
            and timing["calls"]==row["checks"] and len(films)==row["executed"] and timing["available"])
    row.update(preflight)
    matched(row,rows[CONTROL[code]])
    require(bool(order)==(code!="f"))
    tape = films[0] if films else None
    if tape:
        replay.unpack(folder,dict(tape=tape,duration=row["duration"]))
    return g7.plain(dict(source=source,subset=subset,index=index,code=code,case=case,order=order,
                    control=hashes,machine=machine,row=row,scores=scores(row),timing=timing,tape=tape))


def report(folder):
    from . import replay
    from .reference import git,FABLE,CHECKPOINT
    from .twin_read import measured
    guard,d = measured(folder)
    index,code = job(guard["name"])
    case,rows,hashes = controls(index)
    r,src = d["row"],d["source"]
    require(d["case"]==case and d["index"]==index and d["code"]==code and d["control"]==hashes
            and d["name"]==guard["name"] and d["batch"]==BATCH and d["human_interventions"]==0
            and d["machine"]==MACHINES[code] and d["scores"]==scores(r))
    matched(r,rows[CONTROL[code]])
    require(src["fable"]==FABLE and src["checkpoint"]==CHECKPOINT and
            re.fullmatch("[0-9a-f]{40}",src["revision"]) and
            src["files"]=={k:sha(git("show",src["revision"]+":"+k)) for k in FILES})
    require(bool(d["tape"])==bool(r["executed"]))
    if d["tape"]:
        replay.unpack(folder,dict(tape=d["tape"],duration=r["duration"]))
    return dict(**d,guard=guard,baselines={k:scores(q) for k,q in rows.items()})


if __name__=="__main__":
    if sys.argv[1]=="report":
        key, = sys.argv[2:]
        require(re.fullmatch("spoont[01][bdft]-[0-9a-f]{32}",key))
        print(json.dumps(report(twin.BASE/key),sort_keys=True,indent=2,allow_nan=False))
    else:
        key, = sys.argv[1:]
        join.execute(key,BATCH,job,trial,"cx.spoon_trial")
