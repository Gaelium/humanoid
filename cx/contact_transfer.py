"""Physical push comparison with two fixed support models and independent native engines."""
import json
import math
import os
from pathlib import Path
import re
import sys
import time

import numpy as np

from . import plate_contact, rigid
from .co_report import read
from .co_run import JOBS, require
from .feed import save
from .reference import ROOT, sha

OUT = JOBS/"cxpush01"
FILES = ("contact_transfer.py", "patch_warp.py", "CONTACT_TRANSFER.md", "plate_contact.py",
         "rigid.py", "rigid_warp.py", "plate_warp.py", "plate_batch.py")
# Yu et al. Tables III and IV and section V. SI inputs, physical endpoints in mm and degrees.
MEASURED = {"abs": ((.15,.13),(40.1,-67.6,74.7),5.5,3.2),
            "delrin": ((.16,.12),(38.8,-50.7,78.5),3.4,1.3),
            "plywood": ((.28,.24),(36.4,-93.6,70.2),8.1,4.2),
            "pu": ((.29,.28),(40.2,-85.,69.3),11.7,4.5)}
KINDS = ("box","nodes")
SHIFTS = ((0.,0.),(-.0005,0.),(.0005,0.),(0.,-.5),(0.,.5))
MU = sorted(set(x for k in MEASURED.values() for x in k[0]))
WORLD = [(x,s,a) for x in MU for s,a in SHIFTS]
N, INTERVALS, SUB = len(WORLD),1500,20
STEPS = INTERVALS*SUB
# Exact double-precision start points, sampled at 5 ms for both native engines and CUDA.
STROKE = np.array([[-.0225+s,.04975,.02*math.sin(math.radians(a)),-.02*math.cos(math.radians(a))]
                   for _,s,a in WORLD])
PATH = STROKE[None,:,:2]+np.arange(INTERVALS+1)[:,None,None]*.005*STROKE[None,:,2:]
REPORT = np.r_[0,np.arange(19,INTERVALS,20)]


def xml(kind):
    require(kind in KINDS)
    points = ""
    if kind == "nodes":
        a = .045/math.sqrt(3)
        points = "".join(f'<geom type="sphere" pos="{x} {y} -.0055" size=".001" '
                         'contype="0" conaffinity="1"/>'
                         for x in (-a,a) for y in (-a,a))
    inertia = .837*(.09**2+.013**2)/12
    return f"""<mujoco>
    <option timestep=".00025" integrator="implicitfast" cone="elliptic" impratio="8"
     iterations="35" tolerance="1e-9" gravity="0 0 -9.81" jacobian="dense"/>
    <default><geom solref=".005 1" solimp=".94 .99 .001" condim="3"/></default>
    <worldbody>
      <geom name="surface" type="plane" size="1 1 .02" priority="1" friction=".15 .003 .0001"
            contype="1" conaffinity="0"/>
      <body name="slider" pos="0 0 .0065">
        <freejoint name="article"/>
        <inertial pos="0 0 0" mass=".837" diaginertia="{inertia} {inertia} .00113"/>
        <geom name="block" type="box" size=".045 .045 .0065" contype="0"
              conaffinity="{3 if kind=='box' else 2}"/>
        {points}
      </body>
      <body name="rod" pos="0 0 .0065">
        <joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/>
        <geom name="tip" type="sphere" size=".00475" mass="1000" priority="1"
              friction=".25 .003 .0001" contype="2" conaffinity="0"/>
      </body>
    </worldbody></mujoco>"""


def inputs():
    return dict(xml={k:sha(xml(k).encode()) for k in KINDS},
                paths=sha(PATH.tobytes()),tips=sha(STROKE.tobytes()),dt=.00025,
                worlds=[list(x) for x in WORLD],sources={k:sha(read(ROOT/"cx"/k)) for k in FILES},
                intervals=INTERVALS,ticks=STEPS)


def model(kind):
    import mujoco as mj
    m = mj.MjModel.from_xml_string(xml(kind))
    require(m.nq == 9 and m.nv == 8 and m.nu == 0 and m.opt.timestep == .00025
            and m.ngeom == (3 if kind == "box" else 7) and m.geom("surface").id == 0
            and m.geom("tip").id == m.ngeom-1 and m.geom("tip").friction[0] == .25
            and m.body("slider").mass[0] == .837 and m.body("slider").inertia[2] == .00113
            and m.joint("article").qposadr[0] == 0 and m.qpos0[2] == .0065 and m.qpos0[3] == 1.)
    return m


def validate(states):
    require(set(states) == set(KINDS))
    for x in states.values():
        require(x.shape == (INTERVALS,N,17) and np.isfinite(x).all()
                and np.abs(np.linalg.norm(x[:,:,3:7],axis=-1)-1).max() < 1.e-4)


def reference(mode):
    import mujoco as mj
    require(mj.__version__ == plate_contact.VERSIONS[mode] and OUT.resolve() == OUT)
    OUT.mkdir(mode=0o700,exist_ok=True)
    path = OUT/(mode+".npz")
    meta = inputs()
    if mode == "host":
        control("native",meta)
    require(not path.exists() and not path.with_suffix(".json").exists())
    states = {}
    started = time.perf_counter()
    cpu = time.process_time()
    for kind in KINDS:
        m = model(kind)
        d = mj.MjData(m)
        x = states[kind] = np.empty((INTERVALS,N,17))
        for j,(mu,_,_) in enumerate(WORLD):
            mj.mj_resetData(m,d)
            m.geom_friction[0,0] = mu
            for i in range(INTERVALS):
                d.qpos[7:] = PATH[i,j]
                d.qvel[6:] = STROKE[j,2:]
                mj.mj_step(m,d,nstep=SUB)
                x[i,j,:9] = d.qpos
                x[i,j,9:] = d.qvel
            require(not d.warning.number.any() and abs(d.time-7.5) < 1.e-8)
        print(mode,kind,N*STEPS,"steps",flush=True)
    elapsed,cost = time.perf_counter()-started,time.process_time()-cpu
    validate(states)
    require(meta == inputs())
    with path.open("xb") as f:
        np.savez(f,**states)
    save(path.with_suffix(".json"),dict(version=mj.__version__,input=meta,sha256=sha(read(path)),
         steps=len(KINDS)*N*STEPS,validation_s=elapsed,cpu_s=cost,reference=outcome(states)))


def control(mode,meta):
    p = OUT/(mode+".npz")
    raw = read(p.with_suffix(".json"))
    info = json.loads(raw)
    require(info["version"] == plate_contact.VERSIONS[mode] and info["input"] == meta
            and info["steps"] == len(KINDS)*N*STEPS and sha(read(p)) == info["sha256"])
    with np.load(p,allow_pickle=False) as z:
        data = dict(z)
    validate(data)
    require(info["reference"] == outcome(data))
    return data,sha(raw)


def angle_gap(degrees):
    return np.abs((degrees+180.) % 360.-180.)


def end_pose(x):
    q = x[-1,:,3:7]
    w,a,b,c = (q/np.linalg.norm(q,axis=1)[:,None]).T
    yaw = np.rad2deg(np.arctan2(2*(w*c+a*b),1-2*(b*b+c*c)))
    return np.column_stack([1000*x[-1,:,:2],yaw])


def plane(x):
    q = x[:,:,3:7]
    sin_half = np.linalg.norm(q[:,:,1:3],axis=-1)/np.linalg.norm(q,axis=-1)
    tilt = float(np.rad2deg(2*np.arcsin(np.clip(sin_half,0.,1.))).max())
    height = float(1000.*np.max(np.abs(x[:,:,2]-.0065)))
    drift = float(1000.*np.linalg.norm(x[:,:,7:9]-PATH[1:],axis=-1).max())
    return dict(tilt_deg=tilt,height_mm=height,drift_mm=drift,
                valid=tilt <= 1. and height <= .5 and drift <= .1)


def physical(poses):
    """Use the exact shared prediction at 0.28. Keep the measured materials distinct."""
    rows = {}
    for surface,(mu,target,mm,deg) in MEASURED.items():
        for label,f in zip(("initial","worn"),mu,strict=True):
            candidates = poses[[WORLD.index((f,*offset)) for offset in SHIFTS]]
            delta = candidates-target
            centers = np.linalg.norm(delta[:,:2],axis=1)
            angles = angle_gap(delta[:,2])
            dist,yaw = float(centers[0]),float(angles[0])
            rows[surface+"-"+label] = dict(predicted=candidates[0].tolist(),mm=dist,deg=yaw,
                translation_spreads=dist/mm,yaw_spreads=yaw/deg,
                shifted_mm=centers[1:].tolist(),shifted_deg=angles[1:].tolist(),
                max_probe_shift_mm=float(np.linalg.norm(candidates[1:,:2]-candidates[0,:2],axis=1).max()),
                max_probe_yaw_deg=float(angle_gap(candidates[1:,2]-candidates[0,2]).max()))
    return rows


def contrast(a,b):
    gains,losses = {},[]
    for region in ("initial","worn"):
        keys = [key for key in a if key.endswith("-"+region)]
        require(len(keys) == 4)
        for axis,label in (("mm","translation_spreads"),("deg","yaw_spreads")):
            gains[region+"_"+axis] = float(np.median([a[k][axis] for k in keys])-
                                            np.median([b[k][axis] for k in keys]))
            losses += [k+"_"+axis for k in keys if b[k][label]-a[k][label] > 1.]
    return dict(median_reduction=gains,regressed_over_spread=losses,
                improved=not losses and min(gains.values()) > 0.)


def outcome(states):
    limits = {k:plane(x) for k,x in states.items()}
    rows = {k:physical(end_pose(x)) for k,x in states.items()}
    change = contrast(rows["box"],rows["nodes"])
    return dict(plane=limits,central=rows,contrast=change,
                candidate=change["improved"] and all(a["valid"] for a in limits.values()))


def divergence(a,b):
    a,b = a[REPORT].astype(float),b[REPORT].astype(float)
    p,q = a[:,:,3:7],b[:,:,3:7]
    dot = np.abs(np.sum(p*q,axis=-1))/(np.linalg.norm(p,axis=-1)*np.linalg.norm(q,axis=-1))
    delta = a-b
    angles = np.rad2deg(2*np.arccos(np.clip(dot,0.,1.)))
    mm = 1000*np.linalg.norm(delta[:,:,:3],axis=-1)
    linear = np.linalg.norm(delta[:,:,9:12],axis=-1)
    angular = np.linalg.norm(delta[:,:,12:15],axis=-1)
    checks = dict(plate_mm=mm,angle_deg=angles,linear_m_s=linear,angular_rad_s=angular)
    failed = np.logical_or.reduce([d > rigid.LIMITS[k] for k,d in checks.items()])
    first = np.argwhere(failed)
    return dict(worst={k:float(d.max()) for k,d in checks.items()},samples=int(failed.size),
                failed_samples=int(failed.sum()),failed_worlds=np.flatnonzero(failed.any(axis=0)).tolist(),
                onset_ms=int(5*(REPORT[first[0,0]]+1)) if len(first) else None)


def compare(meta,gpu):
    data,hashes = {},{}
    for k in ("native","host"):
        data[k],hashes[k] = control(k,meta)
    validate(gpu)
    data["gpu"] = gpu
    checks = {a+"_"+b:{k:divergence(data[a][k],data[b][k]) for k in KINDS}
              for a,b in (("native","host"),("gpu","native"),("gpu","host"))}
    numeric = all(row["failed_samples"] == 0 for r in checks.values() for row in r.values())
    scored = {k:outcome(x) for k,x in data.items()}
    return dict(cpu=hashes,errors=checks,agreement=numeric,physical=scored,
                further_cpu_test=all(scored[k]["candidate"] for k in hashes),
                further_gpu_test=numeric and all(v["candidate"] for v in scored.values()))


def readback(key):
    from . import gpu_usage, thermal_epoch, warp_run
    folder = thermal_epoch.BASE/key
    stats = gpu_usage.measure(key)
    start,end,record = [json.loads(read(folder/(x+".json"))) for x in ("start","end","result")]
    item = record["work"]
    require(record["task"] == start["task"] == "push" and start["files"] == warp_run.sources("push")
            and start["proof"]["counters"] == end["counters"] and item["input"] == inputs()
            and stats["steps"] == item["steps"] == len(KINDS)*N*STEPS
            and item["repeat_steps"] == item["steps"] and item["bitwise_repeat"])
    path = folder/"trajectory.npz"
    require(sha(read(path)) == item["sha256"])
    with np.load(path,allow_pickle=False) as z:
        data = dict(z)
    for k in KINDS:
        a,b = item["clocks"][k]
        require(a["sha256"] == b["sha256"] == sha(data[k].tobytes())
                and all(0 < x["event_s"] <= x["elapsed_s"] and x["steps"] == STEPS
                and 0 < x["rows"] <= 48 and 0 < x["contacts"] < N*16 for x in (a,b)))
    require(compare(inputs(),data) == item["comparison"])
    print(json.dumps(dict(result=sha(read(folder/"result.json")),verified=True,work=item,guard=stats),
                     sort_keys=True,allow_nan=False))


if __name__ == "__main__":
    from . import cool
    args = sys.argv[1:]
    action = args[-1]
    verify = re.fullmatch("warp-[a-f0-9]{32}",action) is not None
    require((action in plate_contact.VERSIONS or verify) and os.sched_getaffinity(0) == {28}
            and os.getpriority(os.PRIO_PROCESS,0) == 15 and os.environ.get("CUDA_VISIBLE_DEVICES") == ""
            and Path(sys.prefix) == ROOT/(".venv" if action == "native" else ".local/gpu"))
    if len(args) == 1:
        cool.MODULES += ("cx.contact_transfer",)
        sys.argv[1:] = ["--light","cx.contact_transfer","checked",action]
        cool.main()
    else:
        require(args == ["checked",action])
        if verify:
            readback(action)
        else:
            reference(action)
