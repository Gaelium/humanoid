"""Change the collider for one proven interior cylinder contact, with all original vetoes."""
import json
import os
from pathlib import Path
import re
import sys
import time
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from . import delay, mug_prediction as mug, plate_batch, plate_contact, rigid
from .co_report import read
from .co_run import JOBS, require
from .feed import save
from .reference import ROOT,sha

OUT = JOBS/"cxrigid09"
GUARD = "warp-8a42da0dcf20445cb23b32b9c6ef8f5a"
PRIOR = "ccdbb7e54390173a30dd4cb641a3d74d77f26a471fc6bc3eec0c61c4d4a32dae"
FILES = (*delay.FILES,"mug_film.py","TOP_CONTACT.md","top_contact.py","top_warp.py")
RADIUS = float(np.hypot(.037,.004))
RESERVE = 1.e-5


def xml(raw):
    doc = ET.fromstring(raw)
    world, = doc.findall("worldbody")
    table, = world.findall("geom[@name='surface']")
    foot, = world.findall("body[@name='article']/geom[@name='foot']")
    require(table.get("type")=="box" and foot.get("type")=="cylinder")
    x,y,z = map(float,table.get("pos").split())
    hx,hy,hz = map(float,table.get("size").split())
    ET.SubElement(world,"geom",dict(table.attrib,name="worktop_flat",type="plane",
                           pos=f"{x} {y} {z+hz}",size=f"{hx} {hy} .01",rgba="0 0 0 0",
                           contype="2",conaffinity="0"))
    table.set("conaffinity","0")
    foot.set("conaffinity","2")
    return ET.tostring(doc,encoding="utf-8")


def mask(model):
    # The actual engine also filters parent and same-weld pairs. Those are unchanged.
    directed = (model.geom_contype[:,None]&model.geom_conaffinity[None,:])!=0
    both = directed | directed.T
    np.fill_diagonal(both,False)
    return both


def verify_models(a,b):
    i,j = a.geom("foot").id,a.geom("surface").id
    k = b.geom("worktop_flat").id
    ids = np.delete(np.arange(b.ngeom),k)
    require(len(ids)==a.ngeom and list(ids[[i,j]])==[b.geom("foot").id,b.geom("surface").id]
            and a.npair==b.npair==0 and a.nexclude==b.nexclude
            and a.geom_bodyid[j]==b.geom_bodyid[k]==0 and a.geom_bodyid[i]==a.body("article").id
            and a.joint("object").type[0]==mj.mjtJoint.mjJNT_FREE and a.body_parentid[a.body("article").id]==0
            and a.geom_type[j]==mj.mjtGeom.mjGEOM_BOX and a.geom_type[i]==mj.mjtGeom.mjGEOM_CYLINDER
            and b.geom_type[k]==mj.mjtGeom.mjGEOM_PLANE)
    require(np.array_equal(a.geom_pos[i],[0.,0.,.002]) and np.array_equal(a.geom_size[i,:2],[.037,.002])
            and np.array_equal(a.geom_quat[[i,j]],[[1.,0.,0.,0.]]*2)
            and np.all(a.geom_margin[[i,j]]==0.) and np.all(a.geom_gap[[i,j]]==0.)
            and a.opt.timestep==b.opt.timestep==.00025 and b.opt.iterations==35 and b.opt.impratio==8.
            and b.opt.tolerance==1.e-9 and a.opt.enableflags==b.opt.enableflags
            and a.opt.disableflags==b.opt.disableflags)
    for name in ("qpos0","jnt_type","jnt_axis","jnt_range","body_mass","body_inertia","body_pos",
                 "body_quat","body_iquat","body_ipos","body_weldid","actuator_gainprm","actuator_biasprm",
                 "actuator_ctrlrange","actuator_forcerange","actuator_gear","dof_damping","dof_armature"):
        require(np.array_equal(getattr(a,name),getattr(b,name)),name)
    shared = ("geom_quat","geom_friction","geom_solimp","geom_solref",
              "geom_margin","geom_condim","geom_priority","geom_gap")
    if mj.__version__=="3.3.7":
        shared += ("geom_solmix",)
    else:
        require(mj.__version__=="4.1.0" and a.opt.solmix==b.opt.solmix and a.opt.fricmix==b.opt.fricmix)
        shared += ("geom_surfacevel","geom_adhesion")
    for name in shared+("geom_bodyid","geom_type","geom_size","geom_pos"):
        require(np.array_equal(getattr(a,name),getattr(b,name)[ids]),name)
        if name in shared:
            require(np.array_equal(getattr(a,name)[j],getattr(b,name)[k]),name)
    expected = mask(a)
    require(expected[i,j])
    expected[i,j] = expected[j,i] = False
    actual = mask(b)
    require(np.array_equal(actual[np.ix_(ids,ids)],expected)
            and np.flatnonzero(actual[k]).tolist()==[int(ids[i])])
    center,size = a.geom_pos[j],a.geom_size[j]
    require(np.array_equal(b.geom_pos[k],center+[0,0,size[2]]))
    return dict(center=center.tolist(),half=size.tolist(),address=int(b.joint("object").qposadr[0]))


def interior(table,xyz):
    xyz = np.asarray(xyz,dtype=float)
    require(xyz.ndim==3 and xyz.shape[-1]==3 and np.isfinite(xyz).all())
    center,half = map(np.asarray,(table["center"],table["half"]))
    offset = xyz-center
    slack = np.concatenate((half[:2]-np.abs(offset[:,:,:2]),offset[:,:,2:]+half[2]),axis=2)-RADIUS
    minima = slack.min(axis=(0,1))
    require(minima.min()>RESERVE,"Cylinder no longer certified over the finite slab")
    return (minima*1000.).tolist()


def inputs():
    from . import thermal_epoch
    a,x,now,late,meta = mug.inputs()
    folder = thermal_epoch.BASE/GUARD
    raw = read(folder/"result.json")
    require(sha(raw)==PRIOR and raw==read(ROOT/"cx/results/cxrigid04.json") and
            json.loads(read(folder/"end.json"))["files"]["result.json"]==PRIOR)
    history = json.loads(raw)["work"]
    require(history["batch"]==mug.OUT.name and history["input"]==meta and history["bitwise_repeat"] and
            len(late)==347 and meta["worlds"]==695)
    old = {}
    for name in plate_contact.VERSIONS:
        old[name],digest = mug.control(name,meta)
        require(digest==history["cpu_refs"][name])
    p = folder/"predictions.npz"
    require(sha(read(p))==history["sha256"])
    with np.load(p,allow_pickle=False) as f:
        require(np.array_equal(f["now"],now) and np.array_equal(f["late"],late)
                and np.all(f["features"]==f["features"][0]))
        old["gpu"] = f["features"][0]
    changed = xml(read(mug.OUT/"fixture.xml"))
    b = mj.MjModel.from_xml_string(changed.decode())
    table = verify_models(a,b)
    adr = table["address"]
    initial = x["qpos"][None,:,adr:adr+3]
    details = dict(original=PRIOR,asset=sha(changed),table=table,prior=meta,
                   code={k:sha(read(ROOT/"cx"/k)) for k in FILES},
                   initial=interior(table,initial),rounded=interior(table,initial.astype(np.float32)))
    return b,x,now,late,old,details


def pair(a,b,now,late):
    first = delay.responses(a,now,late)
    second = delay.responses(b,now,late)
    require(np.isfinite(a).all() and np.isfinite(b).all())
    return dict(plate_batch.limits(a,b),labels=sorted(first^second),
                positives=[len(first),len(second)],common=sorted(first&second))


def gate(before,after):
    return (set(after["failures"])<set(before["failures"]) and
            set(after["labels"])<=set(before["labels"]))


def examine(old,views,now,late):
    before = pair(old["native"],old["host"],now,late)
    require(len(before["failures"])==12 and before["labels"]==[93])
    after = pair(views["native"]["features"],views["host"]["features"],now,late)
    return dict(original=before,flat=after,try_gpu=gate(before,after),
                changes={k:pair(old[k],views[k]["features"],now,late) for k in views})


def control(mode,meta):
    path = OUT/(mode+".npz")
    raw = read(path.with_suffix(".json"))
    doc = json.loads(raw)
    n = meta["prior"]["worlds"]
    require(doc["input"]==meta and doc["version"]==plate_contact.VERSIONS[mode]
            and doc["sha256"]==sha(read(path)) and doc["steps"]==n*rigid.STEPS
            and 0<doc["peak_constraints"]<=144 and 0<doc["peak_contacts"]<=192)
    with np.load(path,allow_pickle=False) as f:
        data = dict(f)
    trajectory = data.pop("positions")
    require(trajectory.shape==data["counts"].shape==data["omega"].shape==(rigid.STEPS,n,3)
            and data["features"].shape==(n,25) and all(np.isfinite(x).all() for x in data.values())
            and np.array_equal(data["features"][:,22:],data["omega"][-1])
            and np.array_equal(data["features"][:,:3],trajectory[-1])
            and data["counts"].min()>=0 and interior(meta["table"],trajectory)==doc["interior_mm"])
    return data,sha(raw)


def approved(meta,old,now,late):
    views,digests = {},{}
    for key in plate_contact.VERSIONS:
        views[key],digests[key] = control(key,meta)
    decision = examine(old,views,now,late)
    require(decision==json.loads(read(OUT/"gate.json")) and decision["try_gpu"])
    return views,digests


def reference(mode):
    require(mj.__version__==plate_contact.VERSIONS[mode] and OUT.resolve()==OUT)
    b,x,now,late,old,meta = inputs()
    path = OUT/(mode+".npz")
    OUT.mkdir(exist_ok=True,mode=0o700)
    require(not path.exists() and not path.with_suffix(".json").exists() and not (OUT/"gate.json").exists())
    if mode=="host":
        control("native",meta)
    n = len(x["qpos"])
    obj = int(b.body("article").id)
    bodies = b.geom_bodyid
    fixed = b.body_weldid[bodies]==0
    off = int(b.joint("object").dofadr[0])
    adr = meta["table"]["address"]
    d = mj.MjData(b)
    q,v = np.empty((n,b.nq)),np.empty((n,b.nv))
    positions = np.empty((rigid.STEPS,n,3))
    omega = np.empty_like(positions)
    counts = np.zeros(positions.shape,np.int32)
    rows = peak = 0
    t,cpu = time.perf_counter(),time.process_time()
    for i in range(n):
        mj.mj_resetData(b,d)
        for k in plate_batch.FIELDS:
            getattr(d,k)[:] = x[k][i]
        for s in range(rigid.STEPS):
            mj.mj_step(b,d)
            require(not d.warning.number.any() and np.isfinite(d.qpos).all() and
                    np.isfinite(d.qvel).all() and d.nefc<=144 and d.ncon<=192)
            rows,peak = max(rows,d.nefc),max(peak,d.ncon)
            positions[s,i] = d.qpos[adr:adr+3]
            omega[s,i] = d.qvel[off+3:off+6]
            geoms = d.contact.geom
            who = bodies[geoms]==obj
            present = who.any(axis=1)
            active = present&(d.contact.efc_address>=0)
            other = np.where(who[:,0],geoms[:,1],geoms[:,0])
            supported = int(fixed[other[active]].sum())
            counts[s,i] = [present.sum(),int(active.sum())-supported,supported]
        q[i],v[i] = d.qpos,d.qvel
        require(abs(d.time-.005)<1.e-8)
    elapsed,cost = time.perf_counter()-t,time.process_time()-cpu
    slack = interior(meta["table"],positions)
    y = rigid.features(b,q,v)
    require(np.isfinite(y).all() and np.array_equal(y[:,22:],omega[-1]) and
            np.array_equal(y[:,:3],positions[-1]))
    with path.open("xb") as f:
        np.savez(f,features=y,omega=omega,counts=counts,positions=positions)
    save(path.with_suffix(".json"),dict(input=meta,version=mj.__version__,steps=n*rigid.STEPS,
         sha256=sha(read(path)),interior_mm=slack,validation_s=elapsed,cpu_s=cost,
         peak_constraints=int(rows),peak_contacts=int(peak)))
    control(mode,meta)
    print(mode,n*rigid.STEPS,"steps",elapsed,"s, minimum interior bounds mm",slack)
    if mode=="host":
        data = {k:control(k,meta)[0] for k in plate_contact.VERSIONS}
        score = examine(old,data,now,late)
        save(OUT/"gate.json",score)
        print("Flat support CPU disputes",score["flat"]["failures"],score["flat"]["labels"],
              "device eligible",score["try_gpu"])


def evaluate(b,x,now,late,old,meta,data):
    n = len(x["qpos"])
    views,digests = approved(meta,old,now,late)
    require(all(np.isfinite(v).all() for v in data.values()) and
            data["trace"].shape==data["omega"].shape==data["counts"].shape==(rigid.STEPS,n,3)
            and data["counts"].min()>=0 and data["device"].shape==(n,25)
            and data["decisions"].shape==(len(late),3) and data["q"].shape==(n,b.nq)
            and data["v"].shape==(n,b.nv))
    y = rigid.features(b,data["q"].astype(float),data["v"].astype(float))
    require(np.array_equal(y[:,22:],data["omega"][-1]) and np.array_equal(y[:,:3],data["trace"][-1]))
    views["gpu"] = dict(features=y,omega=data["omega"],counts=data["counts"])
    z,d = data["device"],data["decisions"]
    rho = delay.ratios(z,now,late)
    require(np.max(np.abs(rho-d[:,1]))<2.e-5 and
            np.array_equal(delay.review_masks(data["counts"],rho,delay.aliases(x,now,late),now,late),d[:,2]))
    panel = delay.classify_pairs(views,now,late,z,d)
    comparison = examine(old,views,now,late)
    comparison.update(against_original={k:pair(old[k],y,now,late) for k in ("native","host")},
                      prior_gpu={k:pair(old[k],old["gpu"],now,late) for k in ("native","host")},
                      projected={k:pair(old[k],z,now,late) for k in ("native","host")},
                      interior_mm=interior(meta["table"],data["trace"]),device=panel,
                      further_flat_check=panel["within_all"],adopted=False)
    return comparison,digests


def readback(key):
    from . import thermal_epoch,gpu_usage,warp_run
    folder = thermal_epoch.BASE/key
    guard = gpu_usage.measure(key)
    s,e,r = (json.loads(read(folder/(k+".json"))) for k in ("start","end","result"))
    w = r["work"]
    b,x,now,late,old,meta = inputs()
    require(s["task"]==r["task"]=="top" and w["batch"]==OUT.name and w["input"]==meta
            and w["bitwise_repeat"] and len(w["clocks"])==rigid.REPS and not w["additional_task_rows"]
            and s["files"]==warp_run.sources("top") and e["counters"]==s["proof"]["counters"]
            and guard["steps"]==w["steps"]==meta["prior"]["worlds"]*rigid.STEPS*rigid.REPS
            and w["scratch_bytes"]<=w["reserved_bytes"]==1984*2**20)
    p = folder/"predictions.npz"
    require(w["sha256"]==sha(read(p)))
    with np.load(p,allow_pickle=False) as f:
        data = dict(f)
    hashes = {k:sha(v.tobytes()) for k,v in data.items()}
    require(all(c["hashes"]==hashes and 0<c["constraints"]<=144 and c["contacts"]>0
                and c["elapsed_s"]>=c["event_s"]>0 and c["clock"]==rigid.STEPS
                for c in [w["warm"],*w["clocks"]]))
    report,digests = evaluate(b,x,now,late,old,meta,data)
    require(w["comparison"]==report and w["cpu_refs"]==digests)
    print(json.dumps(dict(result=sha(read(folder/"result.json")),verified=True,work=w,guard=guard),
                     sort_keys=True,allow_nan=False))


if __name__=="__main__":
    from . import cool
    args = sys.argv[1:]
    action = args[-1]
    verify = re.fullmatch("warp-[a-f0-9]{32}",action) is not None
    require((action in (*plate_contact.VERSIONS,"inspect","inspect4") or verify)
            and os.sched_getaffinity(0)=={28} and os.getpriority(os.PRIO_PROCESS,0)==15
            and os.environ.get("CUDA_VISIBLE_DEVICES")==""
            and Path(sys.prefix)==ROOT/(".venv" if action in ("native","inspect") else ".local/gpu"))
    if args==[action]:
        cool.MODULES += ("cx.top_contact",)
        sys.argv[1:] = ["--light","cx.top_contact","checked",action]
        cool.main()
    else:
        require(args==["checked",action])
        if verify:
            readback(action)
        elif action in ("inspect","inspect4"):
            b,x,now,late,old,meta = inputs()
            prior = pair(old["native"],old["host"],now,late)
            require(len(prior["failures"])==12 and prior["labels"]==[93])
            print(mj.__version__,b.ngeom,meta["asset"],meta["table"],meta["initial"],meta["rounded"])
        else:
            reference(action)
