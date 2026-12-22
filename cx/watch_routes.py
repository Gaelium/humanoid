"""Camera-only planning and independent side-clearance control for recorded watch updates."""
from dataclasses import asdict
import json
import os
from pathlib import Path
import sys
import time

import numpy as np

from . import cool
from .box_native import BAND
from .co_report import read
from .co_run import JOBS, require
from .feed import save
from .reference import ROOT, sha

OUT = JOBS/"cxroute03"
NEAR = .0025
RATE = 200


def position(room):
    return [room["x"]+room["drive"],room["y"],room["z"],room["yaw"]]


def update(room,place):
    """The archived look retained four scalars. Do not infer new shape or map information."""
    p = np.asarray(place,dtype=np.float64)
    require(p.shape == (4,) and np.isfinite(p).all())
    x,y,z,yaw = p.tolist()
    return dict(room,x=x-room["drive"],y=y,z=z,yaw=yaw)


def response(room,log,detector,params):
    """Consume only the first commit look and never offer motion on a missing object."""
    require(log[0]["what"] == "look" and log[0]["why"] == "first" and log[0]["seen"]
            and log[0]["t"] == 0. and log[0]["place"] == position(room))
    for i,r in enumerate(log[1:],1):
        if r["what"] != "look":
            continue
        if r["why"] != "commit":
            break
        if not r["seen"]:
            require(r["place"] is None)
            return "unseen",None,[]
        candidate = update(room,r["place"])
        reasons,values = detector(room,candidate,params)
        check = log[i+1]
        require(check["what"] == "compare" and check["moved"] == reasons
                and all(abs(check[k]-v) <= 1.e-9 for k,v in values.items()))
        return ("replan",candidate,reasons) if reasons else ("keep",None,[])
    return "no_commit",None,[]


def observations():
    """Revalidate the 20 existing public records, with no new trial or held-out scene."""
    from . import archive, evaluate, frozen, panel, recovery_pairs
    from .reference import FABLE, committed
    from .worker import compact
    subset = frozen.activate()
    batch = "cxrecover01"
    jobs,_ = panel.jobs(batch)
    base = JOBS/batch
    manifest = json.loads(read(base/"manifest.json"))
    require(manifest["batch"] == batch and manifest["fable"] == FABLE and manifest["split"] == "development"
            and manifest["fable_subset"] == subset and manifest["n"] == len(jobs) == 280
            and manifest["jobs_sha256"] == sha(compact([asdict(j) for j in jobs]).encode()))
    public = archive.unique(committed("fxrecover07","csv",{}),archive.recovery_key)
    groups = {k:[] for k in recovery_pairs.ROOTS}
    for enabled,job in recovery_pairs.selection(jobs).values():
        if not enabled:
            continue
        raw = read(base/"completed"/(job.key+".json"))
        saved = json.loads(raw)
        row, = evaluate.audit_job(job,saved,batch,subset)
        key = archive.recovery_key(row)
        require(row["decisions"] == archive.recovery_score(public[key]) and
                job.variant == "watch" and row["source"] == "stale" and job.case["feedback_ms"] == 20)
        run = saved["execution"]
        require(Path(run).name == run and job.key in json.loads(read(base/"launches"/(run+".json")))["jobs"]
                and saved["request"] == json.loads(read(base/"starts"/(job.key+"-"+run+".json")))["request"])
        groups[row["index"]].append((job.case,row,sha(raw)))
    for group in groups.values():
        require(tuple(row["kind"] for _,row,_ in group) == recovery_pairs.SCENARIOS)
    return groups,subset


def camera(case,row):
    """Use the original sensor at reset. The planner never receives the simulated scene."""
    from fable import recover
    from robot.side_view import include
    world = dict(recover.domain.generate(case["task"],case["seed"],case["cell"]))
    world.setdefault("neighbors",[])
    world,events,_ = recover.condition(case,"none",world)
    config = recover.settings(dict(case,mode="A"),world)
    config.update(mode="A",seed=case["seed"])
    plant = recover.Plant(config,world,events,feedback_ms=case["feedback_ms"])
    require(plant.assets == row["assets_sha256"] and plant.stats["initial_sha256"] == row["physical"]["initial_sha256"])
    frame = plant.frame()
    require(plant.i == 0 and sha(frame.astype("<u2").tobytes()) == row["log"][0]["image_sha256"])
    cam = recover.registered(plant.camera.cam,0.)
    raw,_ = recover.estimate(case["task"],cam,frame,sides=False)
    require(raw is not None and position(raw) == row["log"][0]["place"])
    side = include(cam,frame,raw)
    require(position(side) == position(raw))
    return raw,side


def pairs(w):
    """Rigid robot boxes and capsules versus observed returns, excluding moving fingers."""
    import mujoco as mj
    roots = {j for i,j in enumerate(w.m.jnt_bodyid) if w.m.jnt_qposadr[i] in
             np.concatenate(list(w.pad_q.values()))}
    def rigid(i):
        body = w.m.geom_bodyid[i]
        while body:
            if body in roots:
                return False
            body = w.m.body_parentid[body]
        return True
    def allowed(i,j):
        return w.names[i].startswith("observed_side") and w.static[i] and w.robot[j] and rigid(j)
    kept = [(int(i),int(j)) for i,j in zip(w.box_a,w.box_b,strict=True) if allowed(i,j) or allowed(j,i)]
    m = w.m
    panels = [i for i in w.boxes if w.names[i].startswith("observed_side") and w.static[i]]
    links = np.flatnonzero(w.robot & (m.geom_type == int(mj.mjtGeom.mjGEOM_CAPSULE)))
    capsules = [(int(i),int(j)) for i in panels for j in links if rigid(j) and
                (m.geom_contype[i] & m.geom_conaffinity[j] or m.geom_contype[j] & m.geom_conaffinity[i])]
    require(len(roots) == 4 and len(set(kept)) == len(kept) > 0 and len(set(capsules)) == len(capsules)
            and {"aupper","bupper"} <= {w.names[j] for i,j in capsules})
    return kept,capsules


def rotations(quats):
    import mujoco as mj
    result = np.empty((len(quats),9))
    for row,q in zip(result,quats,strict=True):
        mj.mju_quat2Mat(row,q)
    return result.reshape(-1,3,3)


def structure(w,indices):
    """Pass the original kinematic tree and box frames, including all joint anchors."""
    m = w.m
    require(not w.tied and m.body_parentid[0] == 0 and np.all(m.body_parentid[1:] < np.arange(1,m.nbody))
            and set(m.jnt_type.tolist()) <= {0,2,3} and w.margin == BAND)
    for i in np.flatnonzero(m.jnt_type == 0):
        body = m.jnt_bodyid[i]
        require(m.body_parentid[body] == 0 and m.body_jntnum[body] == 1)
    return dict(body=np.column_stack((m.body_parentid,m.body_jntadr,m.body_jntnum)).astype(np.int32),
                joints=np.column_stack((m.jnt_type,m.jnt_qposadr)).astype(np.int32),
                offset=m.jnt_pos.copy(),axis=m.jnt_axis.copy(),zero=m.qpos0.copy(),
                bp=m.body_pos.copy(),br=rotations(m.body_quat),
                links=m.geom_bodyid[indices].astype(np.int32),gp=m.geom_pos[indices].copy(),
                gr=rotations(m.geom_quat[indices]))


def validate(d):
    """Bound all device indices, including the strictly decreasing parent walk."""
    body,joints,q,links = (d[k] for k in ("body","joints","q","links"))
    b,j,g = len(body),len(joints),len(links)
    require(all(x.dtype == np.int32 for x in (body,joints,links))
            and body.shape == (b,3) and joints.shape == (j,2) and links.shape == (g,)
            and q.ndim == 2 and 0 < len(q) <= 28000 and q.shape[1:] == d["zero"].shape
            and d["pose"].shape == (len(q),g,4,3)
            and d["reference"].shape == (len(q),len(d["first"]))
            and np.array_equal(d["reference"] < BAND,d["near"]))
    panel,capsule,control = d["panel"],d["capsule"],d["limbs"]
    require(panel.dtype == capsule.dtype == np.int32 and panel.ndim == 1 and len(panel) > 0
            and panel.shape == capsule.shape and all(np.all((i >= 0) & (i < g)) for i in (panel,capsule))
            and control.dtype == np.float64 and control.shape == (len(q),len(panel))
            and np.isfinite(control).all() and np.all(control <= BAND)
            and d["size"].shape == (g,3) and np.all(d["size"][panel] > 0.)
            and np.all(d["size"][capsule,:2] > 0.) and np.all(d["size"][capsule,2] == 0.))
    for name,shape in (("axis",(j,3)),("offset",(j,3)),("bp",(b,3)),("br",(b,3,3)),
                       ("gp",(g,3)),("gr",(g,3,3))):
        require(d[name].shape == shape)
    require(all(d[k].dtype == np.float64 and np.isfinite(d[k]).all()
                for k in ("q","zero","bp","br","gp","gr","axis","offset","reference")))
    require(np.all((links >= 0) & (links < b)) and body[0,0] == 0 and
            np.all((body[1:,0] >= 0) & (body[1:,0] < np.arange(1,b))))
    for parent,begin,n in body:
        require(n == 0 or (n > 0 and begin >= 0 and int(begin)+int(n) <= j))
        for typ,adr in joints[begin:begin+n]:
            require(typ in (0,2,3) and 0 <= adr < q.shape[1] and
                    (typ != 0 or (n == 1 and parent == 0 and adr+7 <= q.shape[1])))


def trajectory(w,program):
    """Every 200 Hz command, using the planning copy for exact native distances."""
    table,capsules = pairs(w)
    ids = np.unique(table+capsules)
    cols = {p:i for i,p in enumerate(table)}
    limb = {p:i for i,p in enumerate(capsules)}
    limb.update({(j,i):k for k,(i,j) in enumerate(capsules)})
    first,second = np.searchsorted(ids,np.asarray(table)).astype(np.int32).T
    panel,capsule = np.searchsorted(ids,np.asarray(capsules)).astype(np.int32).T
    frames = round(program.duration*RATE)
    require(0 < frames <= 28000)
    ref = np.full((frames,len(table)),BAND)
    limbs = np.full((frames,len(capsules)),BAND)
    pose = np.empty((frames,len(ids),4,3))
    q = np.empty((frames,w.m.nq))
    start = time.perf_counter()
    for j in range(frames):
        phase,goals,base,_,_ = program.at(round(j/RATE,7))
        w.set(*goals,(base,0.,0.))
        q[j] = w.v.qpos
        for i,k,gap in w.contacts():
            index = cols.get((i,k))
            if index is not None:
                require(ref[j,index] == BAND and np.isfinite(gap) and gap < BAND)
                ref[j,index] = gap
            index = limb.get((i,k))
            if index is not None:
                require(np.isfinite(gap))
                limbs[j,index] = min(limbs[j,index],gap)
        require(not w.v.warning.number.any())
        pose[j,:,0] = w.v.geom_xpos[ids]
        pose[j,:,1:] = w.v.geom_xmat[ids].reshape(-1,3,3).transpose(0,2,1)
    seconds = time.perf_counter()-start
    size = w.m.geom_size[ids].copy()
    data = dict(first=first,second=second,size=size,radius=np.linalg.norm(size,axis=1),
                near=(ref < BAND).astype(np.uint8),pose=pose)
    from . import box_data
    box_data.validate(data)
    def stats(gaps,pairs):
        f,p = np.unravel_index(gaps.argmin(),gaps.shape)
        marker = float(gaps[f,p])
        return dict(pairs=len(pairs),min_mm=marker*1000.,
                    near_frames=int((gaps.min(axis=1) < NEAR).sum()),
                    penetrating=int((gaps.min(axis=1) < 0.).sum()),
                    closest=None if marker == BAND else dict(tick=int(f),phase=program.at(round(f/RATE,7))[0],
                                                             names=[w.names[i] for i in pairs[p]]))
    arrays = dict(**data,**structure(w,ids),q=q,reference=ref,panel=panel,capsule=capsule,limbs=limbs)
    return arrays,dict(native_s=seconds,frames=frames,boxes=stats(ref,table),capsules=stats(limbs,capsules))

def prepare():
    import mujoco as mj
    from robot.ledger import canonical
    from . import combine
    require(mj.__version__ == "3.3.7" and OUT.resolve() == OUT and not (OUT/"input.json").exists())
    groups,subset = observations()
    from fable import g7, recover, skills, world
    require(recover.RATE == RATE and skills.NEAR == NEAR)
    OUT.mkdir(mode=0o700,exist_ok=True)
    cases,programs = [],{}
    for index,group in groups.items():
        case,original,_ = group[0]
        raw,side = camera(case,original)
        brief = recover.brief(case)
        require(brief["seed"] == 0 and "room" not in brief and "room_spec" not in brief)
        first = original["log"][0]
        # The two candidate planners get separate copies of the same camera information.
        def plan(label,base,expanded):
            w = world.World(world.settings(brief,expanded))
            machine = combine.robot(w.xml)
            entries = {}
            for role,estimate in (("plain",base),("sides",expanded)):
                digest = sha(canonical(g7.plain(estimate)).encode())
                if digest in programs:
                    entries[role] = digest
                    continue
                name = str(index)+"-"+label+"-"+role
                record = OUT/(name+".json")
                if record.is_file():
                    item = json.loads(read(record))
                    require(item["estimate"] == digest and item["machine"] == machine and item["fable"] == subset)
                    if item.get("data"):
                        require(sha(read(OUT/(name+".npz"))) == item["data"])
                else:
                    with combine.plans(machine,fast=True) as logs:
                        candidate,detail = recover.make_plan(brief,estimate,options=dict(checks=12000))
                    entry, = logs
                    require(entry["input_sha256"] == digest and machine == entry["machine"])
                    item = dict(name=name,estimate=digest,machine=machine,fable=subset,
                                plan=entry,path=detail.get("path_sha256"),refused=detail.get("refused"),
                                side_count=len(expanded.get("observed_sides",[])))
                    if candidate is not None and item["side_count"]:
                        arrays,measured = trajectory(w,candidate)
                        validate(arrays)
                        path = OUT/(name+".npz")
                        with path.open("xb") as f:
                            np.savez(f,**arrays)
                        item.update(geometry=measured,data=sha(read(path)))
                    save(record,g7.plain(item))
                if label == "first" and role == "plain":
                    logged = next(e for e in original["log"] if e["what"] == "plan")
                    require(logged["ok"] and item["path"] == logged["path_sha256"],
                            "First camera plan changed")
                print(name,item["path"],item.get("geometry"),flush=True)
                programs[digest] = item
                entries[role] = digest
            return entries
        initial = plan("first",raw,side)
        for request,row,proof in group:
            obs = row["log"][0]
            require(case == request and obs["image_sha256"] == first["image_sha256"] and
                    next(e for e in row["log"] if e["what"] == "plan")["path_sha256"] ==
                    programs[initial["plain"]]["path"])
            action,seen,reasons = response(raw,row["log"],recover.moved,recover.DEFAULTS)
            revised = None
            if seen is not None:
                revised = plan(row["kind"],seen,update(side,position(seen)))
            cases.append(dict(index=index,task=case["task"],kind=row["kind"],source=proof,
                              image=first["image_sha256"],decision=action,reasons=reasons,
                              initial=initial,revised=revised))
    require(len(cases) == 20 and any(p.get("data") for p in programs.values()))
    save(OUT/"input.json",g7.plain(dict(batch=OUT.name,fable=subset,programs=programs,cases=cases)))
    print("Verified",len(cases),"camera histories and",len(programs),"distinct planning inputs")


if __name__ == "__main__":
    require(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15
            and os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.prefix) == ROOT/".venv")
    if len(sys.argv) == 1:
        cool.MODULES += ("cx.watch_routes",)
        sys.argv[1:] = ["--light","cx.watch_routes","prepare"]
        cool.main()
    else:
        require(sys.argv[1:] == ["prepare"])
        prepare()
