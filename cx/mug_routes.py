"""Prepare continuous path choices from the actual camera estimate passed into G8."""
from itertools import islice
import json
import os
from pathlib import Path
import sys

from . import cool
from .co_report import read
from .co_run import JOBS, require
from .feed import save
from .reference import ROOT, sha

OUT = JOBS/"cxroute01"
STEP = .006


def choices(skill, kin, skills):
    """Produce the three ordered sets of alternatives for each grasp, never a Cartesian product."""
    import numpy as np
    from .motion import moves
    room = skill.room
    require(room["item"] == "mug" and not skill.w.tied)
    origin = np.array([room["x"]+room["drive"], room["y"], room["z"]])
    endpoint, theta = skills.goal_pose(room)
    goal = next(iter(skill.placements(origin,endpoint)))
    for shift in skill.stops():
        for g in islice(skill.grasps(origin,goal,theta),8):
            pick = g.tcp
            put = skills.moved_grasp(pick,origin,goal,theta)
            def moved(p,delta):
                q = np.array(p,copy=True)
                q[:3] += delta
                return q
            approach = [[moved(pick,d),pick] for d in moves(kin,pick,0.)]
            carry = [[pick,*legs,put] for _,legs in skill.carries(pick,put,0.,goal[2]-origin[2])]
            withdraw = [[put,moved(put,d)] for d in moves(kin,put,.066)]
            yield room["drive"]+shift,(approach,carry,withdraw)


def stations(kin,a,b,base):
    import numpy as np
    delta = np.asarray(b)-a
    delta[3] = kin.wrap(delta[3])
    travel = max(np.linalg.norm(delta[:3]),.16*np.abs(delta[3:]).max())
    n = max(2,int(np.ceil(travel/STEP)))
    line = a+np.linspace(0.,1.,n+1)[:,None]*delta
    return np.column_stack((line,np.full(n+1,base)))


def pack(kin, proposals):
    import numpy as np
    parts,indices,segments = [],[0],[0]
    for drive,groups in proposals:
        require(len(groups) == 3 and all(groups))
        approach,carry,withdraw = groups
        pick,put = approach[0][-1],withdraw[0][0]
        require(all(np.array_equal(path[-1],pick) for path in approach)
                and all(np.array_equal(path[0],pick) and np.array_equal(path[-1],put) for path in carry)
                and all(np.array_equal(path[0],put) for path in withdraw),
                "The three stages must meet at the same grasp and release")
        for group in groups:
            for path in group:
                require(len(path) >= 2)
                parts.extend(stations(kin,a,b,drive) for a,b in zip(path,path[1:]))
                segments.append(len(parts))
            indices.append(len(segments)-1)
    require(parts and len(indices)%3 == 1)
    return dict(stations=np.vstack(parts),counts=np.array(list(map(len,parts)),np.int32),
                segments=np.asarray(segments,np.int32),groups=np.asarray(indices,np.int32))


def prepare():
    import mujoco as mj
    import numpy as np
    from . import combine, frozen, ik_panel, join_read, mug_film
    from robot.ledger import canonical
    require(mj.__version__ == "3.3.7" and OUT.resolve() == OUT)
    folder,old = mug_film.identity()
    require(join_read.verified(folder) == old and frozen.activate() == old["source"]["subset"])
    from fable import g7, kin, plan, skills
    raw = read(folder/"observation.json")
    require(sha(raw) == old["observation"])
    instruction, = old["plans"]
    room = json.loads(raw)["raw"]["estimate"]
    require(sha(canonical(g7.plain(room)).encode()) == instruction["input_sha256"])
    skill = g7.skill_for(instruction["brief"],room,{})
    require(combine.robot(skill.w.xml) == instruction["machine"] and not skill.p.calls)
    arrays = pack(kin,choices(skill,kin,skills))
    arrays.update(geometry=ik_panel.geometry(skill.w.arms),weight=plan.WEIGHT.copy())
    require(0 < len(arrays["groups"])-1 <= 120 and len(arrays["stations"]) < 1000000
            and all(np.isfinite(v).all() for v in arrays.values()))
    OUT.mkdir(mode=0o700,exist_ok=True)
    path = OUT/"choices.npz"
    with path.open("xb") as f:
        np.savez(f,**arrays)
    report = dict(batch=OUT.name,source=old["name"],input=instruction["input_sha256"],
                  machine=instruction["machine"],estimate=old["observation"],fable=old["source"]["subset"],
                  sha256=sha(read(path)),steps=len(arrays["stations"]),segments=len(arrays["counts"]),
                  paths=len(arrays["segments"])-1,grasps=(len(arrays["groups"])-1)//3)
    save(OUT/"input.json",report)
    print(json.dumps(report))


if __name__ == "__main__":
    require(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15
            and os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.prefix) == ROOT/".venv")
    if len(sys.argv) == 1:
        cool.MODULES += ("cx.mug_routes",)
        sys.argv[1:] = ["--light","cx.mug_routes","prepare"]
        cool.main()
    else:
        require(sys.argv[1:] == ["prepare"])
        prepare()
