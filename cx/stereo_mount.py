"""Two pinned public mugs from the original mounted right camera. No steps or motor commands."""
import json
import math
import os
from pathlib import Path
import re
import sys
import time

import numpy as np

from cxreal.stereo import Pair,material
from . import combine,join
from .co_report import read
from .co_run import JOBS,require
from .feed import save
from .reference import ROOT,sha

BATCH = "cxreal01"
OUT = JOBS/BATCH
CASES = (0,7)
PANEL = "f06b96ef44ae64e52c8700d3b71beefea57d3bc5b7121b753054fd1665a45a5f"
FILES = ("stereo_mount.py","stereo_draw.py","combine.py","join.py","join_read.py")
REAL = ("STEREO.md","stereo.py","sgbm.py","NOTICE.MIT","SOURCES.md")


def version():
    return {p:sha(read(ROOT/sub/p)) for sub,names in (("cx",FILES),("cxreal",REAL)) for p in names}


def checks():
    raw = read(OUT/"prepared.json")
    control = json.loads(raw)
    require(control["batch"]==BATCH and control["panel"]==PANEL and control["files"]==version()
            and control["native"]=="3.3.7" and [r["i"] for r in control["rows"]]==list(CASES))
    for r in control["rows"]:
        for suffix,key in ((".xml","xml"),(".npz","state")):
            require(sha(read(OUT/(str(r["i"])+suffix)))==r[key])
    return control,sha(raw)


def truth(model,data,camera):
    """Ideal left eye, first geometric hit. Keep labels in the independent scorer."""
    import mujoco as mj
    p = Pair.mounted(camera)
    left,_ = p.centers(camera)
    rays = camera.rays/np.linalg.norm(camera.rays,axis=1,keepdims=True)
    dist = np.empty(len(rays))
    index = np.empty(len(rays),dtype=np.int32)
    mj.mj_multiRay(model,data,left,rays.ravel(),None,1,-1,index,dist,len(rays),4.5)
    z = dist*(rays@camera.axes[2])
    z[~((z>p.near_m)&(z<p.far_m))] = np.nan
    ids = [model.geom("handle"+str(i)).id for i in range(4)]
    body, = set(model.geom_bodyid[ids].tolist())
    obj = np.flatnonzero(model.geom_bodyid==body)
    require(body!=0 and len(obj)>4)
    shape = (camera.height,camera.width)
    return dict(reference=z.reshape(shape),mug=np.isin(index,obj).reshape(shape),
                handle=np.isin(index,ids).reshape(shape))


def prepare():
    import mujoco as mj
    from robot import home_view
    from cxsense import angles
    from . import frozen,join_read,twin
    require(mj.__version__=="3.3.7" and OUT.resolve()==OUT and not OUT.exists())
    wall = time.monotonic()
    archived = read(ROOT/"cx/results/cxjoin01_integrated.json")
    require(sha(archived)==PANEL)
    panel = json.loads(archived)
    registered = join.sources(join.FILES)
    require(panel["complete"] and frozen.activate()==panel["subset"])
    from fable import sight,g7
    nominal, = [r for r in sight.requests(["mug"]) if r["cell"]=="nominal"]
    rows = []
    captures = {}
    for i in CASES:
        name = f"join{i}i"
        previous, = [r for r in panel["rows"] if r["name"]==name]
        path, = twin.BASE.glob(name+"-*/end.json")
        done = join_read.verified(path.parent)
        require(sha(read(path.parent/"result.json"))==previous["result_sha256"]
                and done["observation"]==previous["observation_sha256"])
        override,world = angles.scene(*join.CASES[i])
        case = sight.inherited(dict(nominal,room_spec=world,seed=override["seed"]),"S")
        require(all(case[k]==v for k,v in override.items()) and case["sense_sides"])
        ident = combine.inspect(case,world)[0]
        _,model,data,xml = home_view.initial(case,world)
        require(ident==done["binding"] and sha(xml.encode())==ident["assets"]
                and ident["machine"]==previous["machine_sha256"])
        begin = time.monotonic()
        camera,_,image = home_view.camera_frame(case,model,data)
        elapsed = time.monotonic()-begin
        require(sha(image.astype("<u2").tobytes())==previous["image_sha256"]==done["values"]["image"])
        original = json.loads(read(path.parent/"observation.json"))["raw"]
        pose = estimate(camera,image)
        require(pose.get("room")==original["estimate"] and "room" in pose)
        ref = truth(model,data,camera)
        arrays = dict(qpos=data.qpos.copy(),qvel=data.qvel.copy(),mocap_pos=data.mocap_pos.copy(),
                      mocap_quat=data.mocap_quat.copy(),types=model.geom_type.copy(),sizes=model.geom_size.copy(),
                      positions=data.geom_xpos.copy(),rotations=data.geom_xmat.copy(),depth=image)
        captures[i] = xml,arrays,ref
        rows.append(dict(i=i,case=join.CASES[i],xml=ident["assets"],image=previous["image_sha256"],
                         state_hash=ident["initial"],stowed_s=elapsed,old=pose,
                         control=previous["result_sha256"]))
    OUT.mkdir(mode=0o700)
    for row in rows:
        n = str(row["i"])
        xml,data,labels = captures[row["i"]]
        with (OUT/(n+".xml")).open("xb") as f:
            f.write(xml.encode())
        for suffix,entry,group in ((".npz","state",data),("-score.npz","score",labels)):
            path = OUT/(n+suffix)
            with path.open("xb") as f:
                np.savez(f,**group)
            row[entry] = sha(read(path))
    control = dict(batch=BATCH,panel=PANEL,files=version(),native=mj.__version__,inputs=registered,
                   rows=rows,seconds=time.monotonic()-wall,steps=0)
    save(OUT/"prepared.json",g7.plain(control))
    print(BATCH,"verified stowed inputs",list(CASES),checks()[1])


def estimate(camera,image):
    from robot import depth_pose
    t = time.monotonic()
    try:
        room,note = combine.direct("mug",camera,image)
    except depth_pose.Unseen as exc:
        return dict(refused=str(exc),seconds=time.monotonic()-t)
    require(note["direction"]=="direct_stem" and not note["second"])
    from fable import g7
    return dict(room=g7.plain(room),votes=note["votes"],seconds=time.monotonic()-t)


def outcome(world,pose):
    from robot.home_percept import pose_score
    if "room" not in pose:
        return dict(meets=False,directed=False,refused=pose["refused"],seconds=pose["seconds"])
    d = pose["room"]
    truth_angle = world["yaw"]+(math.pi if world["shape"]=="variant" else 0.)
    delta = d["yaw"]-truth_angle
    error = abs(math.degrees(math.atan2(math.sin(delta),math.cos(delta))))
    score = pose_score(world,d)
    return dict(meets=score["meets"] and error<=6.,directed=error<=6.,handle_deg=error,
                pose=score,votes=pose["votes"],seconds=pose["seconds"])


def masks(reference,region):
    """Three pixels inward from an independently labeled mask or >20 mm range jump."""
    import cv2
    require(region.shape==reference.shape and region.dtype==np.bool_)
    inside = region&np.isfinite(reference)
    if not region.any():
        return None
    edge = np.zeros_like(region)
    for axis in (0,1):
        diff = np.abs(np.diff(reference,axis=axis))>.020
        near,far = (slice(1,None),slice(None,-1)) if axis==0 else (slice(None),slice(None))
        top,bottom = (slice(1,None),slice(None,-1)) if axis==1 else (slice(None),slice(None))
        edge[near,top] |= diff
        edge[far,bottom] |= diff
    interior = cv2.erode(inside.astype(np.uint8),np.ones((7,7),np.uint8),
                         borderType=cv2.BORDER_CONSTANT,borderValue=1).astype(bool)
    changes = cv2.dilate(edge.astype(np.uint8),np.ones((5,5),np.uint8)).astype(bool)
    return region,inside&(~interior|changes)


def report(key):
    import cv2
    import mujoco as mj
    from robot import home_view
    from . import frozen,gpu_usage,thermal_epoch
    from cxsense import angles
    require(mj.__version__=="3.3.7" and re.fullmatch("warp-[0-9a-f]{32}",key))
    control,digest = checks()
    usage = gpu_usage.measure(key)
    folder = thermal_epoch.BASE/key
    result = json.loads(read(folder/"result.json"))
    meta = json.loads(read(folder/"start.json"))
    gpu = result["work"]
    require(gpu["batch"]==BATCH and result["task"]==meta["task"]=="mountpair" and
            gpu["steps"]==usage["steps"]==4 and gpu["control"]==digest and gpu["engine"]=="4.1.0"
            and all(meta["files"][k]==control["files"][k] for k in FILES))
    require(control["inputs"]==join.sources(join.FILES) and frozen.activate()==json.loads(
            read(ROOT/"cx/results/cxjoin01_integrated.json"))["subset"])
    from fable import g7
    rows = []
    camera = home_view.calibration("right")
    pair = Pair.mounted(camera)
    for r,draw in zip(control["rows"],gpu["rows"],strict=True):
        i = r["i"]
        path = folder/(str(i)+"-rgb.npz")
        require(i==draw["i"] and sha(read(path))==draw["pair"])
        with np.load(path,allow_pickle=False) as f:
            left,right = f["left"],f["right"]
        z,matching = pair.match(left,right)
        t = time.monotonic()
        image = pair.project(z,camera)
        project_s = time.monotonic()-t
        estimate_now = estimate(camera,image)
        # Score only once the new estimator has finished. Never pass a reference mask to it.
        ref = OUT/(str(i)+"-score.npz")
        require(sha(read(ref))==r["score"])
        metrics = {}
        with np.load(ref,allow_pickle=False) as f:
            for tag in ("field","mug","handle"):
                inside = np.ones(z.shape,bool) if tag=="field" else f[tag]
                mask = masks(f["reference"],inside)
                metrics[tag] = None if mask is None else material(z,f["reference"],*mask)
        _,world = angles.scene(*join.CASES[i])
        rows.append(dict(i=i,case=join.CASES[i],control=outcome(world,r["old"]),
                         stereo=outcome(world,estimate_now),scores=metrics,matcher=matching,
                         project_s=project_s,valid_midpoints=int((image>0).sum()),
                         estimated_sha256=sha(image.astype("<u2").tobytes())))
    answer = dict(batch=BATCH,rows=rows,usage=usage,draw=gpu,opencv=cv2.__version__,
                  numpy=np.__version__,native=mj.__version__,guard=key,prepared=digest,
                  dynamics_steps=0,physical_data=0,human_interventions=0)
    print(json.dumps(g7.plain(answer),indent=2,allow_nan=False))


if __name__=="__main__":
    from . import cool
    require(os.sched_getaffinity(0)=={28} and os.getpriority(os.PRIO_PROCESS,0)==15
            and os.environ.get("CUDA_VISIBLE_DEVICES")=="" and Path(sys.prefix)==ROOT/".venv")
    args = sys.argv[1:]
    if len(args)==1:
        require(args[0]=="prepare" or re.fullmatch("warp-[0-9a-f]{32}",args[0]))
        cool.MODULES += ("cx.stereo_mount",)
        sys.argv[1:] = ["--light","cx.stereo_mount","checked",*args]
        cool.main()
    else:
        require(len(args)==2 and args[0]=="checked")
        if args[1]=="prepare":
            prepare()
        else:
            report(args[1])
