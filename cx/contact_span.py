"""Read the nominal contact sections from verified integrated motions without stepping the plant."""
from collections import Counter, defaultdict
import json
import math
import os
from pathlib import Path
import sys
import tempfile

import mujoco as mj
import numpy as np

from hardware.cx_cost.hand_fit import PROFILES
from . import join_evidence, replay, twin
from .co_report import read
from .co_run import JOBS, require
from .feed import save
from .reference import ROOT,sha

OUT = JOBS/"cxspan01"
PANELS = {"view":("cxjoin01",8,"join","seconds"),"watch":("cxjoin02",13,"joinwatch","sim_s")}
EPS_MM = 1.e-6
PARTS = ("pad","strip","nose")


def band(z_mm,dist_mm):
    require(math.isfinite(z_mm) and math.isfinite(dist_mm))
    delta = abs(dist_mm)*.5+EPS_MM
    return max(0.,abs(z_mm)-delta),abs(z_mm)+delta


def width(profile,p):
    return .5*profile[p["part"]!="pad"]


def opposed(contacts):
    return {key[0] for key in contacts if key[1]=="l" and key[0]+"r" in contacts}


def check_profile(points,profile):
    require(profile in PROFILES)
    all_pts,possible,certain = (defaultdict(set) for _ in range(3))
    inside = outside = 0
    for p in points:
        side = p["side"]
        t = p["tick"]
        require(side in ("al","ar","bl","br") and p["part"] in PARTS)
        all_pts[t].add(side)
        lo,hi = band(p["z_mm"],p["distance_mm"])
        h = width(profile,p)
        if hi < h:
            certain[t].add(side)
            inside += 1
        if lo <= h:
            possible[t].add(side)
        else:
            outside += 1
    paired = {i:opposed(sides) for i,sides in all_pts.items() if opposed(sides)}
    loss = [i for i,s in paired.items() if s-opposed(possible[i])]
    at_risk = [i for i,s in paired.items() if s-opposed(certain[i])]
    require(set(loss) <= set(at_risk) <= set(paired))
    return dict(inside=inside,outside=outside,uncertain=len(points)-inside-outside,
                opposed=len(paired),loss=len(loss),at_risk=len(at_risk),
                first_loss=min(loss,default=None),first_risk=min(at_risk,default=None))


def summary(points):
    first = Counter(p["part"] for p in points)
    witness = {}
    for part in PARTS:
        members = [p for p in points if p["part"]==part]
        if not members:
            continue
        def need(p):
            return band(p["z_mm"],p["distance_mm"])[1]
        p = max(members,key=need)
        witness[part] = dict(half_mm=need(p),contact=p)
    return dict(contacts=len(points),by_part=dict(first),by_jaw=dict(Counter(p["side"] for p in points)),
                positive_gap=sum(p["distance_mm"]>0. for p in points),witness=witness,
                sampled_frames=len({p["tick"] for p in points}),
                profiles={f"{h}/{n}":check_profile(points,(h,n)) for h,n in PROFILES})


def shapes(m):
    indices = {}
    for side in ("al","ar","bl","br"):
        ids = [m.geom(side+k).id for k in PARTS]
        require(len(set(m.geom_bodyid[ids]))==1 and int(m.geom_bodyid[ids[0]])>0)
        for part,g in zip(PARTS,ids,strict=True):
            local = np.empty(9)
            mj.mju_quat2Mat(local,m.geom_quat[g])
            box = part != "nose"
            expected = mj.mjtGeom.mjGEOM_BOX if box else mj.mjtGeom.mjGEOM_CYLINDER
            half = 52. if part=="pad" else 32.
            require(m.geom_type[g]==expected and abs(1.e3*m.geom_size[g,2 if box else 1]-half)<EPS_MM
                    and abs(m.geom_pos[g,2])<1.e-9 and abs(abs(local[8])-1.)<1.e-12)
            indices[g] = (side,part,local.reshape(3,3)[:,2].copy())
    require(len(indices)==12)
    return indices


def observe(m,poses):
    indices = shapes(m)
    item = int(m.jnt_bodyid[m.joint("object").id])
    article = set(np.flatnonzero(m.body_weldid[m.geom_bodyid]==m.body_weldid[item]).tolist())
    require(item>0 and m.body_weldid[item]>0 and article and not article.intersection(indices))
    require(poses.shape[1]==m.nq)
    state = mj.MjData(m)
    points = []
    error = 0.
    inactive = 0
    for i,q in enumerate(poses):
        state.qpos[:] = q
        mj.mj_fwdPosition(m,state)
        require(not state.warning.number.any() and np.array_equal(q,state.qpos))
        for contact in state.contact:
            a,b = map(int,contact.geom)
            if b in indices:
                a,b = b,a
            if a not in indices or b not in article:
                continue
            if contact.efc_address<0 or contact.exclude:
                inactive += 1
                continue
            side,part,z = indices[a]
            body = int(m.geom_bodyid[a])
            offset = contact.pos-state.geom_xpos[a]
            span = float(offset @ state.geom_xmat[a].reshape(3,3)[:,2])
            local = (contact.pos-state.xpos[body]) @ state.xmat[body].reshape(3,3)
            check = float((local-m.geom_pos[a]) @ z)
            require(math.isfinite(span) and abs(span-check) <= 1.e-9)
            error = max(error,abs(span-check))
            points.append(dict(tick=i,time_s=i/20.,side=side,part=part,article_geom=b,
                               distance_mm=float(1000.*contact.dist),z_mm=1000.*span))
    return points,dict(projection_error_m=error,inactive=inactive)


def analyze(panel):
    batch,n,prefix,duration = PANELS[panel]
    panel_raw = read(ROOT/f"cx/results/{batch}_integrated.json")
    result = json.loads(panel_raw)
    require(result["batch"]==batch and result["complete"] and result["completed"]==result["expected"])
    rows = sorted((r for r in result["rows"] if r["code"]=="i"),key=lambda r:r["index"])
    require(len(rows)==n and len({r["machine_sha256"] for r in rows})==1)
    records = []
    path = OUT/panel
    require(path.resolve()==path)
    path.mkdir(mode=0o700,parents=True,exist_ok=False)
    for i,r in enumerate(rows):
        name = f"{prefix}{i}i"
        require(r["name"]==name and r["index"]==i)
        folder, = twin.BASE.glob(name+"-*/end.json")
        folder = folder.parent
        record = join_evidence.PANEL[panel].verified(folder)
        require(json.loads(json.dumps(join_evidence.action(record,panel)))==r)
        row = dict(name=name,case=r["case"],strict=r["outcome"]["strict"],frames=r["frames"],
                   result=r["result_sha256"],tape=r["tape_sha256"])
        if not r["tape_sha256"]:
            require(r["frames"]==0 and not row["strict"])
            records.append(dict(row,span=None))
            continue
        arrays = replay.unpack(folder,dict(tape=record["tape"],duration=record["values"][duration]))
        with tempfile.NamedTemporaryFile(dir=path,suffix=".mjb") as f:
            f.write(arrays["model"].tobytes())
            f.flush()
            m = mj.MjModel.from_binary_path(f.name)
        points,stats = observe(m,arrays["qpos"])
        save(path/(name+".json"),points)
        row.update(span=summary(points),checks=stats,points_sha256=sha(read(path/(name+".json"))))
        print(name,r["frames"],len(points),row["span"]["by_part"],flush=True)
        records.append(row)
    source = {k:sha(read(ROOT/k)) for k in ("cx/contact_span.py","cx/CONTACT_SPAN.md",
              "cx/join_evidence.py","cx/replay.py","hardware/cx_cost/hand_fit.py")}
    save(path/"summary.json",dict(batch=OUT.name,panel=panel,comparison=sha(panel_raw),
         mujoco=mj.__version__,rows=records,sources=source,extra_task_rows=0,dynamics_steps=0))


if __name__ == "__main__":
    from . import cool
    args = sys.argv[1:]
    require(os.sched_getaffinity(0)=={28} and os.getpriority(os.PRIO_PROCESS,0)==15 and
            os.environ.get("CUDA_VISIBLE_DEVICES")=="" and Path(sys.prefix)==ROOT/".venv"
            and mj.__version__=="3.3.7" and args[0] in PANELS)
    if len(args)==1:
        cool.MODULES += ("cx.contact_span",)
        sys.argv[1:] = ["--light","cx.contact_span",args[0],"checked"]
        cool.main()
    else:
        require(args[1:]==["checked"])
        analyze(args[0])
