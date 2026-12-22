"""Independent controls for a public pre-drive push, with recorded delayed actuator inputs."""
import json
from copy import deepcopy
import os
from pathlib import Path
import sys
import time
from unittest.mock import patch

import mujoco as mj
import numpy as np

from . import cool, plate_batch, plate_contact, rigid, watch_routes
from .co_report import read
from .co_run import JOBS, require
from .feed import save
from .reference import ROOT, sha

OUT = JOBS/"cxrigid06"
ROOTS = {"cup":2,"block":201}
HOLD = 400
PULSE = 24
COUNT = 770
STEP = .00025
LIMIT = .010


def forces(actual,mass):
    """Measured and still controls first, then the fixed direction and magnitude grid."""
    theta = np.arange(96)*2.*np.pi/96
    direction = np.column_stack([np.cos(theta),np.sin(theta),np.zeros_like(theta)])
    grid = np.linspace(5.5,8.,8)[:,None,None]*direction
    values = np.vstack((actual,np.zeros(3),mass*grid.reshape(-1,3)))
    require(mass > 0 and values.shape == (COUNT,3) and np.isfinite(values).all() and
            5.5*mass <= np.linalg.norm(actual) <= 8.*mass and not values[:,2].any()
            and len(np.unique(values.astype(np.float32),axis=0)) == COUNT)
    return values


def model_ok(m):
    require(m.opt.timestep == STEP and not m.na and not m.nmocap and
            m.opt.integrator == mj.mjtIntegrator.mjINT_IMPLICITFAST and
            m.opt.cone == mj.mjtCone.mjCONE_ELLIPTIC and
            m.opt.jacobian == mj.mjtJacobian.mjJAC_AUTO and not mj.mj_isSparse(m)
            and 32 < m.nv <= 60 and not m.nplugin)
    return dict(nq=m.nq,nv=m.nv,nu=m.nu,nbody=m.nbody,ngeom=m.ngeom,iterations=m.opt.iterations,
                labels=sha(json.dumps(rigid.inventory(m),sort_keys=True).encode()))


def capture(task):
    """Invoke the original instrumented native wait once, stopping before any drive command."""
    from robot.home import state_hash
    groups,subset = watch_routes.observations()
    from fable import hardware,recover
    from fable.world import stub_plan
    case,row,source = next(x for x in groups[ROOTS[task]] if x[1]["kind"] == "push_wait")
    require(case["task"] == task and row["attempts"][0]["start_s"] == HOLD/200
            and recover.RATE == 200 and recover.DEFAULTS["shift_xy"] == LIMIT)
    world = dict(recover.domain.generate(task,case["seed"],case["cell"]))
    world.setdefault("neighbors",[])
    world,events,detail = recover.condition(case,"push_wait",world)
    event, = events
    require(event["kind"] == "push" and event["ticks"] == PULSE and detail == row["condition"])
    start = int(event["at"])
    require(0 < start <= HOLD-PULSE)
    config = recover.settings(dict(case,mode="A"),world)
    config.update(mode="A",seed=case["seed"])
    p = recover.Plant(config,world,events,feedback_ms=case["feedback_ms"])
    m,d = p.m,p.v
    xml = hardware.build(dict(config,room=world),stub_plan())[3].encode()
    require(p.assets == row["assets_sha256"] == sha(xml) and p.count == rigid.STEPS
            and state_hash(d) == row["physical"]["initial_sha256"] and p.mass > 0.)
    inventory = model_ok(m)
    ex = recover.Executor(p,case,policy="watch",source="stale",wait=HOLD,look_at=HOLD//2,
                          options=dict(checks=12000))
    room = ex.observe("first")
    first = ex.log[0]
    require(all(first[k] == row["log"][0][k] for k in ("seen","image_sha256","place")))
    require(room is not None and p.camera.sensor.count == 1)
    second = deepcopy(p.camera)
    looks = {}
    def image(name,camera):
        require(camera.sensor.count == 1 and ex.sig is not None)
        travel = float(ex.sig["odo"])
        frame = camera.observe(m,d)
        estimate,_ = recover.estimate(task,recover.registered(camera.cam,travel),frame,sides=True)
        result = dict(tick=p.i,travel=travel,image=sha(frame.astype("<u2").tobytes()),
                      seen=estimate is not None)
        if estimate is not None:
            changes,dist = recover.moved(room,estimate,recover.DEFAULTS)
            result.update(place=watch_routes.position(estimate),changes=changes,delta=dist,
                          panels=len(estimate.get("observed_sides",[])))
        looks[name] = recover.g7.plain(result)
        return frame
    states = dict(first=d.joint("object").qpos.copy())
    xslice = slice(m.joint("object").qposadr[0],m.joint("object").qposadr[0]+7)
    ctrl,load,pos,vel,contact,robot = [],[],[],[],[],[]
    base = m.body("base").id
    root = m.body_rootid[m.geom_bodyid]
    apply = p.mass*np.asarray(event["accel"])
    command = mj.mj_step
    def step(plant,data):
        require(plant is m and data is d)
        expected = np.zeros_like(d.xfrc_applied)
        if start <= p.i < start+PULSE:
            expected[p.obj,:3] = apply
        require(np.array_equal(d.xfrc_applied,expected))
        if p.i >= start:
            ctrl.append(d.ctrl.copy())
            load.append(d.qfrc_applied.copy())
        command(plant,data)
        require(not data.warning.number.any())
        if p.i >= start:
            contact.append(int(d.nefc))
            pairs = root[d.contact.geom]
            if np.any(np.any(pairs == base,axis=1) & np.any(pairs == p.obj,axis=1)):
                robot.append(len(ctrl)-1)
    with patch.object(mj,"mj_step",step):
        for tick in range(HOLD):
            if tick == start:
                for k in ("qpos","qvel","qacc_warmstart"):
                    states[k] = getattr(d,k).copy()
                states["time"] = np.asarray(d.time)
            ex.tick("Observe",ex.stow,0.,watch=False)
            if tick+1 == HOLD//2:
                states["midpoint"] = d.joint("object").qpos.copy()
                states["image_mid"] = image("midpoint",second)
            if tick >= start:
                pos.append(d.qpos.copy())
                vel.append(d.qvel.copy())
    states["image_end"] = image("end",p.camera)
    require(state_hash(d) == row["attempts"][0]["start_sha256"] and
            abs(d.time-HOLD/200.) < 1.e-8 and len(ctrl) == rigid.STEPS*(HOLD-start)
            and p.i == HOLD and p.events[0]["fired"] == start)
    states.update(ctrl=np.stack(ctrl),loads=np.stack(load),pos=np.stack(pos),vel=np.stack(vel),
                  force=forces(apply,p.mass),pulse_state=states["qpos"][xslice].copy())
    states["features"] = rigid.features(m,states["pos"],states["vel"])
    require(all(np.isfinite(x).all() for x in states.values()))
    info = dict(task=task,source=source,fable=subset,first_image=first["image_sha256"],
                asset=sha(xml),inventory=inventory,post=state_hash(d),force_tick=start,mass=p.mass,
                control_steps=HOLD*rigid.STEPS,steps=len(ctrl),constraint_peak=max(contact),
                robot_contact=robot,worlds=COUNT,looks=looks)
    return xml,states,info


def native(task):
    xml,arrays,meta = capture(task)
    folder = OUT/task
    file = folder/"fixture.xml"
    if not file.exists():
        with file.open("xb") as f:
            f.write(xml)
    require(read(file) == xml)
    return arrays,meta


def control(task,mode):
    p = OUT/task/(mode+".npz")
    raw = read(p.with_suffix(".json"))
    meta = json.loads(raw)
    require(meta["version"] == plate_contact.VERSIONS[mode] and meta["task"] == task
            and sha(read(p)) == meta["sha256"] and meta["worlds"] == COUNT
            and meta["steps"] == rigid.STEPS*(HOLD-meta["force_tick"]))
    with np.load(p,allow_pickle=False) as z:
        arrays = dict(z)
    require(all(np.isfinite(x).all() for x in arrays.values()))
    return arrays,meta,sha(raw)


def fixture(task):
    x,meta,digest = control(task,"native")
    raw = read(OUT/task/"fixture.xml")
    require(sha(raw) == meta["asset"])
    m = mj.MjModel.from_xml_string(raw.decode())
    require(model_ok(m) == meta["inventory"] and x["ctrl"].shape == (meta["steps"],m.nu)
            and x["loads"].shape == (meta["steps"],m.nv)
            and x["features"].shape == (HOLD-meta["force_tick"],25)
            and np.array_equal(x["force"],forces(x["force"][0],meta["mass"])))
    return m,x,meta,digest


def host(task):
    """Replay only the measured pulse suffix once in the other native solver."""
    m,x,meta,digest = fixture(task)
    d = mj.MjData(m)
    for key in ("qpos","qvel","qacc_warmstart"):
        getattr(d,key)[:] = x[key]
    d.time = float(x["time"])
    obj,base = m.body("article").id,m.body("base").id
    root = m.body_rootid[m.geom_bodyid]
    pos,vel,peak,contact = [],[],0,[]
    for i,(cmd,load) in enumerate(zip(x["ctrl"],x["loads"],strict=True)):
        d.ctrl[:] = cmd
        d.qfrc_applied[:] = load
        d.xfrc_applied[obj,:3] = x["force"][0] if i < PULSE*rigid.STEPS else 0.
        mj.mj_step(m,d)
        peak = max(peak,int(d.nefc))
        require(not d.warning.number.any())
        pairs = root[d.contact.geom]
        if np.any(np.any(pairs == base,axis=1) & np.any(pairs == obj,axis=1)):
            contact.append(i)
        if (i+1)%rigid.STEPS == 0:
            pos.append(d.qpos.copy())
            vel.append(d.qvel.copy())
    require(abs(d.time-HOLD/200.) < 1.e-8)
    features = rigid.features(m,pos,vel)
    return dict(features=features,pos=np.stack(pos),vel=np.stack(vel)),dict(
        task=task,native=digest,steps=meta["steps"],force_tick=meta["force_tick"],worlds=COUNT,
        versions=plate_batch.limits(x["features"],features),robot_contact=contact,constraint_peak=peak)


def prepare(mode,task):
    require(mj.__version__ == plate_contact.VERSIONS[mode] and OUT.resolve() == OUT)
    folder = OUT/task
    folder.mkdir(mode=0o700,parents=True,exist_ok=True)
    path = folder/(mode+".npz")
    require(folder.resolve() == folder and not path.exists() and not path.with_suffix(".json").exists())
    tic = time.perf_counter()
    arrays,meta = (native if mode == "native" else host)(task)
    seconds = time.perf_counter()-tic
    with path.open("xb") as f:
        np.savez(f,**arrays)
    save(path.with_suffix(".json"),dict(**meta,sha256=sha(read(path)),version=mj.__version__,wall_s=seconds))
    print(mode,task,meta["steps"],"affected steps,",meta["constraint_peak"],"constraints,",seconds,"s")


def timing(poses,speed,x,start):
    """Use state for physical displacement labels alone. Never feed poses to a controller."""
    require(poses.ndim == 3 and poses.shape == (HOLD-start,speed.shape[1],7)
            and speed.shape == poses.shape[:2] and np.isfinite(poses).all() and np.isfinite(speed).all())
    dist = np.linalg.norm(poses[:,:,:2]-x["first"][:2],axis=2)
    moved = dist > LIMIT
    half = HOLD//2
    if start < half:
        mid = moved[half-start-1]
    else:
        mid = np.full(len(moved[-1]),np.linalg.norm(x["midpoint"][:2]-x["first"][:2]) > LIMIT)
    final = moved[-1]
    first = np.where(moved.any(axis=0),moved.argmax(axis=0)+start+1,-1)
    tilted = poses[:,:,4:6]
    quat = poses[:,:,3:]
    norm = np.sum(quat**2,axis=2)
    require(np.max(abs(norm-1.)) < .001)
    tilt = np.arccos(np.clip(1.-2.*np.sum(tilted**2,axis=2)/norm,-1.,1.))
    def counts(mask):
        return int(np.sum(mask))
    def one(i):
        return dict(first=bool(moved[0,i]),midpoint=bool(mid[i]),end=bool(final[i]),
                    first_crossing=int(first[i]),mm=1000.*float(dist[-1,i]),speed=float(speed[-1,i]))
    return dict(measured=one(0),still=one(1) if len(final)>1 else None,
                first_tick=counts(moved[0]),midpoint=counts(mid),end=counts(final),
                missed_midpoint=counts(final & ~mid),midpoint_only=counts(mid & ~final),
                recrossed=counts(np.any(moved[:-1] & ~moved[1:],axis=0)),
                too_fast=counts(speed[-1] > .05),tilted=counts(np.max(tilt,axis=0) > np.deg2rad(12.)),
                earliest=int(first[first>0].min()) if np.any(first>0) else None,
                latest=int(first.max()) if np.any(first>0) else None)


if __name__ == "__main__":
    args = sys.argv[1:]
    mode,task = args[-2:]
    require(mode in plate_contact.VERSIONS and task in ROOTS and os.sched_getaffinity(0) == {28}
            and os.getpriority(os.PRIO_PROCESS,0) == 15 and os.environ.get("CUDA_VISIBLE_DEVICES") == ""
            and Path(sys.prefix) == ROOT/(".venv" if mode == "native" else ".local/gpu"))
    if len(args) == 2:
        cool.MODULES += ("cx.watch_pulse",)
        sys.argv[1:] = ["--light","cx.watch_pulse","verify",mode,task]
        cool.main()
    else:
        require(args == ["verify",mode,task])
        prepare(mode,task)
