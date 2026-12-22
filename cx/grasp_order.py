"""Order the original grip candidates. Every motion still goes through the full native planner."""
import json
import os
from pathlib import Path
import sys
import time

import numpy as np

from . import combine, frozen, ik_bench, ik_panel, join, join_read, watch_routes
from .box_native import BAND
from .co_report import read
from .co_run import JOBS, require
from .feed import save
from .reference import ROOT, sha

OUT = JOBS/"cxorder01"
NOVEL = ("bar",-78.75)
FILES = ("GRASP_ORDER.md","grasp_order.py","grasp_warp.py","watch_warp.py","watch_routes.py",
         "ik_bench.py","ik_panel.py","ik_warp.py","box_native.py","box_data.py","box_device.py",
         "box_warp.py","trajectory_warp.py","trajectory_boxes.py","motion.py","combine.py")
ROOM,HAND,TIP = 1,2,3
NORMAL,NEAR,GRASP,ENTER = .008,.0025,.002,.0008


def tiers(margin,dist,roles):
    """Independent host reduction. Joint limits and openings must hold on one branch."""
    n = margin.shape[1]//4
    require(n > 0 and margin.shape == (4,4*n) and dist.shape == (4*n,roles.shape[1])
            and roles.shape[0] == 2 and np.isfinite(margin).all() and np.isfinite(dist).all())
    m = margin.reshape(4,n,4)
    x = dist.reshape(n,4,-1).transpose(1,0,2)
    arms = np.repeat(roles,2,axis=0)
    def low(code):
        return np.where(arms[:,None,:] == code,x,BAND).min(axis=2)
    room = low(ROOM)
    fit = (low(HAND) >= GRASP) & (low(TIP) >= ENTER) & (room >= NEAR)
    endpoints = (m[:,:,0] >= 0.) & (m[:,:,-1] >= 0.)
    rank = np.where(~(fit & endpoints),3,
                    np.where(m.min(axis=2) < 0.,2,np.where(room < NORMAL,1,0)))
    return rank.min(axis=0).astype(np.int32)


def permutation(ranks):
    require(ranks.dtype == np.int32 and ranks.ndim == 1 and 0 < len(ranks) <= 1024 and
            np.all((ranks >= 0) & (ranks <= 3)))
    return np.argsort(ranks,kind="stable")


def labels(grasps):
    from fable import g7
    from robot.ledger import canonical
    values = [[g.label,g.tcp,g.width,g.force,g.family] for g in grasps]
    return sha(canonical(g7.plain(values)).encode())


def pairs(w):
    """Exclude self pairs. The unchanged native planner checks them on each candidate."""
    roles = np.zeros((2,len(w.box_a)),dtype=np.int32)
    for rob,other in ((w.box_a,w.box_b),(w.box_b,w.box_a)):
        roles[:,w.robot[rob] & w.static[other]] = ROOM
        for i,tag in enumerate("ab"):
            hand = w.robot[rob] & w.hand[tag][rob] & w.article[other]
            roles[i,hand] = HAND
            roles[i,hand & w.tip[tag][rob] & w.handle[other]] = TIP
    use = np.any(roles != 0,axis=0)
    require(all(np.all((roles == k).any(axis=1)) for k in (ROOM,HAND,TIP)))
    return use,np.ascontiguousarray(roles[:,use])


def proposals(skill):
    from fable import skills,world
    w,d = skill.w,skill.room
    require(d["item"] == "mug" and w.margin == BAND and not w.tied and not skill.p.calls
            and (skill.p.need,skills.NEAR,skill.p.grasp,world.ENTER)==(NORMAL,NEAR,GRASP,ENTER))
    origin = np.array([d["x"]+d["drive"],d["y"],d["z"]])
    target,theta = skills.goal_pose(d)
    goal = next(iter(skill.placements(origin,target)))
    grasps = list(skill.grasps(origin,goal,theta))
    base = d["drive"]+skill.stops()[0]
    poses = []
    for g in grasps:
        pick = g.tcp
        put = skills.moved_grasp(pick,origin,goal,theta)
        arch = [skills.shifted(p,(0.,0.,.058)) for p in (pick,put)]
        poses.extend([pick,*arch,put])
    use,roles = pairs(w)
    w.set(w.stow["a"],w.stow["b"],(base,0.,0.))
    arrays = dict(stations=np.column_stack((poses,np.full(len(poses),base))),
                  counts=np.full(len(grasps),4,dtype=np.int32),geometry=ik_panel.geometry(w.arms),
                  template=w.v.qpos.copy(),addr=np.asarray([np.r_[w.q[t],w.pad_q[t],w.weight_q[t]]
                                                          for t in "ab"],np.int32),
                  counter=np.asarray([w.weight_len]),opening=np.asarray([min(.104,g.width+.026) for g in grasps]),
                  roles=roles,first=w.box_i[use].astype(np.int32),second=w.box_j[use].astype(np.int32),
                  size=w.box_size.copy(),radius=np.linalg.norm(w.box_size,axis=1),
                  **watch_routes.structure(w,w.boxes))
    return arrays,labels(grasps)


def validate(a):
    n,p,g = len(a["counts"]),len(a["first"]),len(a["size"])
    require(0 < n <= 1024 and 4 <= p <= 8192 and 0 < g <= 512 and 4*n*p <= 10000000)
    require(a["geometry"].shape == (2,17) and a["stations"].shape == (4*n,7)
            and (a["counts"] == 4).all() and (a["stations"][:,6] == a["stations"][0,6]).all()
            and a["roles"].shape == (2,p) and a["size"].shape == (g,3) and a["radius"].shape == (g,)
            and a["first"].shape == a["second"].shape == (p,) and (a["first"] >= 0).all()
            and (a["first"] < a["second"]).all() and (a["second"] < g).all()
            and np.all((a["roles"] >= 0) & (a["roles"] <= TIP)) and np.all(a["size"] > 0.)
            and np.allclose(np.linalg.norm(a["size"],axis=1),a["radius"],rtol=1.e-14,atol=0.))
    require(a["addr"].shape == (2,9) and np.unique(a["addr"]).size == 18
            and a["template"].shape == a["zero"].shape and min(a["addr"].flat) >= 0
            and max(a["addr"].flat) < len(a["template"]) and a["counter"].shape == (1,)
            and a["opening"].shape == (n,) and np.all((a["opening"] > 0.) & (a["opening"] <= .104)))
    for k,v in a.items():
        expected = np.int32 if k in {"body","joints","links","addr","first","second","roles","counts"} else np.float64
        require(v.dtype == expected and np.isfinite(v).all(),k)
    b,j = len(a["body"]),len(a["joints"])
    require(a["body"].shape == (b,3) and a["joints"].shape == (j,2) and a["links"].shape == (g,)
            and np.all((a["links"] >= 0) & (a["links"] < b)) and a["body"][0,0] == 0
            and np.all((a["body"][1:,0] >= 0) & (a["body"][1:,0] < np.arange(1,b))))
    for k,v in (("bp",b),("br",b),("gp",g),("gr",g),("offset",j),("axis",j)):
        require(a[k].shape == ((v,3,3) if k.endswith("r") else (v,3)))
    for parent,start,count in a["body"]:
        require(count == 0 or (count > 0 and start >= 0 and int(start)+int(count) <= j))
        for typ,adr in a["joints"][start:start+count]:
            require(typ in (0,2,3) and 0 <= adr < len(a["zero"]) and
                    (typ != 0 or (count == 1 and parent == 0 and adr+7 <= len(a["zero"]))))


def reference(w,a):
    from fable import kin
    ik,_ = ik_bench.vector(kin,a)
    n = len(a["counts"])
    ids = w.boxes
    lookup = {(ids[i],ids[j]):u for u,(i,j) in enumerate(zip(a["first"],a["second"],strict=True))}
    require(len(lookup) == len(a["first"]))
    pose = np.empty((4*n,len(ids),4,3))
    dist = np.full((4*n,len(lookup)),BAND)
    for idx in range(4*n):
        k,t = divmod(idx,4)
        tag = ik_panel.GROUPS[t][0]
        q = [w.stow["a"],w.stow["b"]]
        q[t//2] = ik["joints"][t,4*k]
        gap = [a["opening"][k] if s == tag else .092 for s in "ab"]
        w.set(*q,(a["stations"][4*k,6],0.,0.),gap)
        for i,j,value in w.contacts():
            col = lookup.get((i,j))
            if col is not None:
                require(dist[idx,col] == BAND and np.isfinite(value) and value < BAND)
                dist[idx,col] = value
        require(not w.v.warning.number.any())
        pose[idx,:,0] = w.v.geom_xpos[ids]
        pose[idx,:,1:] = w.v.geom_xmat[ids].reshape(-1,3,3).transpose(0,2,1)
    ranks = tiers(ik["margin"],dist,a["roles"])
    return dict(**ik,pose=pose,dist=dist,ranks=ranks)

def known(subset):
    """Recover only the camera estimate and robot declaration. Separate baselines for scoring."""
    from fable import g7
    from robot.ledger import canonical
    panel = json.loads(read(ROOT/"cx/results/cxjoin01_integrated.json"))
    require(panel["complete"] and panel["completed"] == 36 and panel["subset"] == subset)
    for idx in range(8):
        name = f"join{idx}i"
        obj, = [r for r in panel["rows"] if r["name"] == name]
        end, = join.twin.BASE.glob(name+"-*/end.json")
        row = join_read.verified(end.parent)
        require(row["source"]["subset"] == subset and row["values"]["strict"] and
                row["guard"]["hashes"]["result.json"] == obj["result_sha256"])
        ctl, = row["plans"]
        raw = read(end.parent/"observation.json")
        room = json.loads(raw)["raw"]["estimate"]
        require(sha(raw) == obj["observation_sha256"] and
                sha(canonical(g7.plain(room)).encode()) == ctl["input_sha256"])
        yield name,dict(room=room,brief=ctl["brief"],machine=ctl["machine"],image=row["values"]["image"])


def novel():
    from cxsense import angles
    from fable import sight
    nominal, = [r for r in sight.requests(["mug"]) if r["cell"] == "nominal"]
    override,scene = angles.scene(*NOVEL)
    spec = dict(nominal,room_spec=scene,seed=override["seed"])
    case = sight.inherited(spec,"S")
    require(all(case[k] == v for k,v in override.items()) and case["sense_sides"])
    ident = combine.inspect(case,scene)[0]
    frame = sight.observe(case,scene)
    require(ident["assets"] == frame["assets_sha256"] and ident["initial"] == frame["initial_sha256"])
    room,_ = combine.direct("mug",frame["camera"],frame["image"])
    return spec,ident,dict(room=room,brief=sight.brief(case),machine=ident["machine"],image=frame["image_sha256"])


def prepare():
    import mujoco as mj
    from . import box_data
    require(mj.__version__ == "3.3.7" and NOVEL not in join.CASES)
    subset = frozen.activate()
    from fable import g7
    source = join.sources(join.FILES)
    source.update(subset=subset,trial={k:sha(read(ROOT/"cx"/k)) for k in FILES})
    items = [*known(subset),("novel",novel()[2])]
    require(len(items) == 9 and len({x["image"] for _,x in items}) == 9)
    OUT.mkdir(mode=0o700,exist_ok=True)
    rows = []
    for name,item in items:
        start,cpu = time.perf_counter(),time.process_time()
        skill = g7.skill_for(item["brief"],item["room"],{})
        require(combine.robot(skill.w.xml) == item["machine"])
        inputs,identity = proposals(skill)
        validate(inputs)
        prepare_s,prepare_cpu = time.perf_counter()-start,time.process_time()-cpu
        tic = time.perf_counter()
        ref = reference(skill.w,inputs)
        elapsed = time.perf_counter()-tic
        table = {k:inputs[k] for k in ("first","second","size","radius")}
        box_data.validate(dict(**table,near=(ref["dist"] < BAND).astype(np.uint8),pose=ref["pose"]))
        path = OUT/(name+".npz")
        with path.open("xb") as f:
            np.savez(f,**inputs,**{"ref_"+k:v for k,v in ref.items()})
        rows.append(dict(name=name,parameters=item,sha256=sha(read(path)),labels=identity,
                         grasps=len(inputs["counts"]),pairs=ref["dist"].size,
                         preparation_s=prepare_s,preparation_cpu_s=prepare_cpu,reference_s=elapsed))
        print(name,rows[-1]["grasps"],rows[-1]["pairs"],"pairs",elapsed,flush=True)
    save(OUT/"input.json",g7.plain(dict(batch=OUT.name,source=source,rows=rows)))


def fixture():
    raw = read(OUT/"input.json")
    panel = json.loads(raw)
    require(panel["batch"] == OUT.name and panel["source"]["trial"] == {k:sha(read(ROOT/"cx"/k)) for k in FILES}
            and panel["source"]["subset"] == frozen.digest(frozen.sources()) and
            [r["name"] for r in panel["rows"]] == [f"join{i}i" for i in range(8)]+["novel"])
    return panel["rows"],sha(raw)

def prioritize(grasps,indices,identity):
    """Stable full permutation, never deletion. Bind each index to the proposed grip bytes."""
    require(labels(grasps) == identity and all(type(k) is int for k in indices) and
            sorted(indices) == list(range(len(grasps))))
    return [grasps[i] for i in indices]


def plan(item,screen):
    from unittest.mock import patch
    from fable import sight,skills
    from . import forward
    param = item["parameters"]
    original = skills.PickPlace.grasps
    calls = []
    def ranked(skill,origin,goal,theta):
        options = list(original(skill,origin,goal,theta))
        if calls:
            return options
        require(not skill.log["stop"], "The proposed first stop is unavailable")
        calls.append(True)
        return prioritize(options,screen["order"],item["labels"])
    with forward.installed(), combine.plans(param["machine"],fast=True) as plans, \
            patch.object(skills.PickPlace,"grasps",ranked):
        _,program,info = sight.plan(param["brief"],param["room"],{})
    require(calls == [True] and len(plans) == 1 and plans[0]["calls"] == info["checks"])
    return dict(**plans[0],feasible=program is not None and bool(program.check["feasible"]))


def gate(key):
    from . import gpu_usage,thermal_epoch
    inputs,digest = fixture()
    usage = gpu_usage.measure(key)
    folder = thermal_epoch.BASE/key
    data = json.loads(read(folder/"result.json"))
    screen = data["work"]
    meta = json.loads(read(folder/"start.json"))
    require(data["task"] == "order" and screen["batch"] == OUT.name and screen["agreement"]
            and screen["control"] == digest and screen["steps"] == usage["steps"]
            and meta["proof"]["boot_sha256"] == thermal_epoch.boot()
            and meta["proof"]["counters"] == thermal_epoch.counters()[1]
            and all(meta["files"][k] == sha(read(ROOT/"cx"/k)) for k in FILES))
    for item,row in zip(inputs,screen["rows"],strict=True):
        require(row["agreement"] and row["repeat"] and row["check"]["passed"]
                and item["name"] == row["name"] and item["labels"] == row["labels"])
        p = OUT/(item["name"]+".npz")
        require(sha(read(p)) == item["sha256"])
        with np.load(p,allow_pickle=False) as f:
            require(permutation(f["ref_ranks"]).tolist() == row["order"])
    return inputs,screen


def compare(key):
    import mujoco as mj
    require(mj.__version__ == "3.3.7")
    frozen.activate()
    inputs,screen = gate(key)
    observed = []
    for item,row in zip(inputs,screen["rows"],strict=True):
        record = plan(item,row)
        name = item["name"]
        result = dict(name=name,plan=record,preparation_s=item["preparation_s"],gpu_s=row["selection_s"],
                      warm_s=item["preparation_s"]+row["selection_s"]+record["wall_s"],
                      cold_s=item["preparation_s"]+row["selection_s"]+row["setup_s"]+record["wall_s"])
        if name != "novel":
            end, = join.twin.BASE.glob(name+"-*/end.json")
            baseline = join_read.verified(end.parent)
            ref, = baseline["plans"]
            require(ref["input_sha256"] == record["input_sha256"] and ref["machine"] == record["machine"])
            match = ("command","duration","force_N","gap_m","screen_mm")
            result.update(exact=record["feasible"] and all(record.get(k) == ref[k] for k in match),
                          original=ref,same_pace=baseline["guard"].get("schedule") == "isolated-1:7")
        observed.append(result)
        print(name,record["feasible"],record["candidates"],result.get("exact"),result["warm_s"],flush=True)
    def costs(rows):
        used = [r for r in rows if r["same_pace"]]
        before = sum(r["original"]["wall_s"] for r in used)
        warm,cold = [sum(r[k] for r in used) for k in ("warm_s","cold_s")]
        return dict(matched=[r["name"] for r in used],original_s=before,warm_s=warm,cold_s=cold,
                    improvement_warm=1.-warm/before,improvement_cold=1.-cold/before)
    bars = costs(observed[6:8])
    exact = all(r["exact"] for r in observed[:8])
    summary = dict(batch=OUT.name,device=key,rows=observed,bars=bars,easy=costs(observed[:6]),all_exact=exact,
                   eligible_for_review=exact and bars["improvement_warm"] >= .10 and observed[-1]["plan"]["feasible"])
    save(OUT/"comparison.json",summary)
    print(json.dumps({k:v for k,v in summary.items() if k != "rows"}))


if __name__ == "__main__":
    import re
    from . import cool
    args = sys.argv[1:]
    require(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15 and
            os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.prefix) == ROOT/".venv")
    if len(args) == 1:
        require(args[0] == "prepare" or re.fullmatch("warp-[0-9a-f]{32}",args[0]))
        cool.MODULES += ("cx.grasp_order",)
        sys.argv[1:] = ["--light","cx.grasp_order","verify",*args]
        cool.main()
    else:
        action,key = args
        require(action == "verify")
        if key == "prepare":
            prepare()
        else:
            require(re.fullmatch("warp-[0-9a-f]{32}",key))
            compare(key)
