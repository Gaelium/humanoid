"""Validate and bridge recorded native kinematics into a separate optical runtime."""
from hashlib import sha256
import io
import json
from pathlib import Path
import tempfile

import mujoco as mj
import numpy as np

from robot import home, home_view, instruments, machine
from robot.ledger import canonical
from . import overload, raygeometry, standstill, study

BATCH = "cxwheel02"
BRIDGE = BATCH+"bridge"
NATIVE = study.SCRATCH/BRIDGE
DEVICE = study.SCRATCH/BATCH
PANEL = study.ROOT/"cxsense/cxwheel01.json"
FILES = ("rolling_store.py","rolling.py","rolling_protocol.md","overload.py","standstill.py",
         "wheels.py","cxwheel01.json","cxview02.json","cxview02.csv","lag.py","still.py",
         "still_study.py","pairs.py","fusion.py","motion_frames.py","raybench.py","raycross.py",
         "raygeometry.py","raykernels.py","../cx/replay.py")


def require(value, message):
    if not value:
        raise ValueError(message)


def expected():
    panel = json.loads(PANEL.read_bytes())
    require(panel["source"]=="dcf77e9f4f4d22089708380e668d006f01f26acd"
            and panel["batch"]=="cxwheel01" and panel["windows"]==8494
            and len(panel["recordings"])==20, "Different wheel control")
    for name, digest in panel["files"].items():
        require(study.digest((study.ROOT/name).read_bytes())==digest, "Different control source")
    return panel


def schedule():
    todo = {"/".join(r[k] for k in ("task","cell","mode")):(r,) for r in expected()["recordings"]}
    require(len(todo)==20 and len({v[0]["sha256"] for v in todo.values()})==20, "Repeated capture")
    return todo


def identity(*, renderer=None, native_digest=None):
    extras = [(study.ROOT/"cxsense"/p).resolve() for p in FILES]
    source = dict(exposures=8534, windows=8494, renderer=renderer, native=native_digest)
    return study.identity(BATCH if renderer else BRIDGE, source, extras)


def setup(record):
    case, = [c for c in study.requests() if (c["task"],c["cell"])==(record["task"],record["cell"])]
    world = home_view.environment(case)
    b,m,v,xml = home_view.initial(case,world)
    require(case["seed"]==record["seed"] and study.digest(canonical(world).encode())==record["room"]
            and study.digest(xml.encode())==record["assets_sha256"]==record["frame_assets_sha256"]
            and home.state_hash(v)==record["initial_sha256"], "Unmatched original scene or pose")
    return b,m,v


def layout(m):
    labels = []
    for kind,n in (("joint",m.njnt),("actuator",m.nu),("body",m.nbody),("geom",m.ngeom)):
        labels.append([getattr(m,kind)(j).name for j in range(n)])
    return study.digest(study.compact([labels,m.jnt_qposadr.tolist(),m.actuator_trnid.tolist()]).encode())


def geometry(m):
    ids = raygeometry.visible(m)
    return dict(ids=ids, kinds=m.geom_type[ids], sizes=m.geom_size[ids])


def arm_drives(s,m):
    require(s.n==2 and s.wrist_clock and len(s.ids)==12, "Unexpected arm model")
    axes = np.arange(12).reshape(2,6)[:,:3].ravel()
    aids = s.ids[axes]
    expected = [tag+axis for tag in ("a","b") for axis in ("lift","shoulder","elbow")]
    require([m.actuator(i).name for i in aids]==expected
            and [m.joint(i).name for i in s.jids[axes]]==expected
            and not np.intersect1d(aids,s.wrist_ids).size, "Drive is on a different servo loop")
    gain = m.actuator_gainprm[aids,0]
    peak = m.actuator_forcerange[aids,1]
    require(np.all(m.actuator_forcelimited[aids]) and np.array_equal(gain,s.kp[axes])
            and np.array_equal(peak,s.limit[axes]) and np.all(m.actuator_gear[aids,0]==1.)
            and np.array_equal(m.actuator_biasprm[aids,1],-gain), "Unexpected position drive")
    return axes,aids,gain,peak


def native(control):
    from cx.replay import unpack
    from . import wheels
    digest, unique, _ = wheels.ledger()
    record = unique[control["sha256"]]
    require(digest==expected()["rows_sha256"], "Different recorded trajectories")
    b, rebuilt, _ = setup(record)
    z = unpack(wheels.SOURCE,record)
    with tempfile.NamedTemporaryFile(dir=NATIVE, suffix=".mjb") as file:
        file.write(z["model"].tobytes())
        file.flush()
        m = mj.MjModel.from_binary_path(file.name)
    require(layout(m)==layout(rebuilt), "Native layout differs")
    v = mj.MjData(m)
    s = machine.Servo(b,m,v)
    sensor = instruments.Sensors(s,record["seed"],0.)
    axes,aids,gain,peak = arm_drives(s,m)
    geometry0 = geometry(m)
    ids = geometry0["ids"]
    count = len(z["t"])
    encoder = np.empty((count,6))
    pos = np.empty((count,len(ids),3))
    rotation = np.empty((count,len(ids),9))
    for i in range(count):
        for key in ("qpos","qvel","ctrl"):
            getattr(v,key)[:] = z[key][i]
        mj.mj_fwdPosition(m,v)
        require(not np.any(v.warning.number),"Native kinematic warning")
        encoder[i] = sensor.position()[0][axes]
        pos[i] = v.geom_xpos[ids]
        rotation[i] = v.geom_xmat[ids]
    latch = overload.saturated(encoder,z["ctrl"][:,aids],sensor.res[axes],gain,peak)
    angles = z["qpos"][:,sensor.wq]
    gate = standstill.veto(z["t"],np.rint(angles*(1./standstill.COUNT)),
                           z["ctrl"][:,s.wheel], z["t"][2:])
    require(gate.valid.all(),"Invalid drive evidence")
    root = int(m.joint("chassis").qposadr[0])
    motion = wheels.target_motion(z["qpos"][:,root:root+7])
    require(wheels.score(gate.combined,z["t"][2:],motion)==control["policies"]["P"]
            and control["moving"]==int((motion>=standstill.LIMIT).sum()), "Different prior P result")
    with tempfile.NamedTemporaryFile(dir=NATIVE,prefix="kinematic-",suffix=".npz",delete=False) as file:
        np.savez(file, **geometry0, pos=pos, rotation=rotation,
                 **{k:z[k] for k in ("qpos","qvel","ctrl")}, times=z["t"],
                 wheels=gate.combined, motion=motion, latch=latch[2:])
    path = Path(file.name)
    alarm = round(float(z["t"][np.argmax(latch)]),4) if latch.any() else None
    ref = {key:record[key] for key in ("task","cell","mode","seed","room","assets_sha256",
                                        "frame_assets_sha256","initial_sha256")}
    hit = record.get("event_s",{}).get("collision")
    require((hit is not None)==("collision" in record["events"]), "Different collision indications")
    return dict(record=ref,layout=layout(m),file=path.name,sha256=sha256(path.read_bytes()).hexdigest(),
                size=path.stat().st_size, tape=control["sha256"], frames=count, alarm_s=alarm,contact_s=hit)


def read_journal(path, batch, jobs):
    meta = json.loads((path/"manifest.json").read_bytes())
    raw = (path/"rows.jsonl").read_bytes()
    rows = list(map(json.loads,raw.splitlines()))
    require(raw.endswith(b"\n") and [r["id"] for r in rows]==list(jobs)
            and meta["identity"]["batch"]==batch, "Incomplete journal")
    return meta, study.digest(raw), rows


def prepared():
    controls = schedule()
    meta, digest, rows = read_journal(NATIVE,BRIDGE,controls)
    old = meta["identity"]
    current = identity()
    require(all(old[k]==current[k] for k in ("files","spec","checkpoint","cases_sha256","threads"))
            and old["packages"]["mujoco"]=="3.3.7", "Unmatched native generation")
    todo = {}
    for i,row in enumerate(rows):
        key = row["id"]
        control, = controls[key]
        require(row["tape"]==control["sha256"] and row["frames"]==control["windows"]+2
                and key=="/".join(row["record"][p] for p in ("task","cell","mode")), "Wrong tape")
        todo[key] = (i,row,control)
    return meta,digest,todo


def load(row):
    path = NATIVE/row["file"]
    require(path.parent==NATIVE and path.name==row["file"] and path.resolve()==path
            and path.suffix==".npz" and path.stat().st_size==row["size"],"Invalid bridge")
    raw = path.read_bytes()
    require(study.digest(raw)==row["sha256"],"Changed bridge")
    with np.load(io.BytesIO(raw),allow_pickle=False) as data:
        z = dict(data)
    n = row["frames"]
    require(np.allclose(z["times"],np.arange(n)*.05,atol=1.e-6,rtol=0.)
            and all(len(z[k])==n-2 for k in ("latch","wheels","motion"))
            and all(len(z[k])==n for k in ("qpos","qvel","ctrl","pos","rotation"))
            and all(np.isfinite(x).all() for x in z.values()),"Missing kinematic frame")
    return z
