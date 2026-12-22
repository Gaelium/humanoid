"""Native signed box clearances on the verified G8 mug motion. No planner inputs or stepping."""
import json
import os
from pathlib import Path
import sys
import time

import numpy as np

from . import box_data, cool, mug_film
from .box_native import BAND
from .co_report import read
from .co_run import JOBS, require
from .feed import save
from .reference import ROOT, sha

OUT = JOBS/"cxroute02"
EPS = 1.e-9


def stress():
    d = box_data.stress()
    poses = []
    for tilt in (.01,.3,.9,1.2):
        c,s = np.cos(tilt),np.sin(tilt)
        r = np.array([[c,s,0.],[-s,c,0.],[0.,0.,1.]]) @ np.array([[1.,0.,0.],[0.,c,s],[0.,-s,c]])
        for x in (.045,.065,.085,.096,.12):
            for z in (.05,.12,.132,.15):
                poses.append([[np.zeros(3),*np.eye(3)],[[x,.078,z],*r]])
    d["pose"] = np.concatenate((d["pose"],np.asarray(poses)))
    d["near"] = np.concatenate((d["near"],np.zeros((len(poses),1),np.uint8)))
    box_data.validate(d)
    return d


def distances(exact,d):
    """Apply the frozen Fable broad phase and narrow phase to the entire trajectory."""
    p,a,b,z = (d[k] for k in ("pose","first","second","size"))
    # Restore the exact row-major layout World.contacts obtains by indexing geom_xmat.
    # Strided columns can select a different contraction order even in float64.
    x = np.ascontiguousarray(p[:,:,0])
    rot = np.ascontiguousarray(p[:,:,1:].swapaxes(-1,-2))
    half = (np.abs(rot) @ z[None,:,:,None])[...,0]
    lower = (np.abs(x[:,a]-x[:,b])-half[:,a]-half[:,b]).max(axis=-1)
    frame,k = np.nonzero(lower < BAND)
    i,j = a[k],b[k]
    out = np.full(lower.shape,BAND)
    value = exact.boxes(x[frame,i],rot[frame,i],z[i],x[frame,j],rot[frame,j],z[j],limit=BAND)
    out[frame,k] = np.minimum(value,BAND)
    return out


def compare(ref,pred):
    require(pred.shape == ref.shape and pred.dtype == ref.dtype == np.float64
            and np.isfinite(ref).all() and np.isfinite(pred).all())
    worst = float(np.abs(ref-pred).max())
    changed = {str(limit):int(np.count_nonzero((ref < limit) != (pred < limit)))
               for limit in (0.,.0002,.0008,.002,.008,BAND)}
    return dict(max_abs_m=worst,changed=changed,passed=worst <= EPS and not any(changed.values()))


def prepare():
    import mujoco as mj
    from cxsense import angles
    from . import combine, frozen, join, join_read, replay
    require(mj.__version__ == "3.3.7" and OUT.resolve() == OUT)
    folder,old = mug_film.identity()
    require(join_read.verified(folder) == old and frozen.activate() == old["source"]["subset"])
    from fable import exact, sight, world
    nominal, = [r for r in sight.requests(["mug"]) if r["cell"] == "nominal"]
    override,scene = angles.scene(*join.CASES[0])
    case = sight.inherited(dict(nominal,room_spec=scene,seed=override["seed"]),"S")
    w = world.World(world.settings(case,scene))
    require(sha(w.xml.encode()) == old["binding"]["assets"] and combine.robot(w.xml) == old["binding"]["machine"]
            and w.margin == BAND and np.all(w.box_size > 0))
    arrays = replay.unpack(folder,dict(tape=old["tape"],duration=old["values"]["seconds"]))
    n = len(arrays["t"])
    require(n == mug_film.N and arrays["qpos"].shape == (n,w.m.nq))
    pairs = list(zip(w.box_a.tolist(),w.box_b.tolist(),strict=True))
    indices = {pair:k for k,pair in enumerate(pairs)}
    require(len(indices) == len(pairs))
    pose = np.empty((n,len(w.boxes),4,3))
    ordered = np.full((n,len(pairs)),BAND)
    start = time.perf_counter()
    for k,pos in enumerate(arrays["qpos"]):
        w.v.qpos[:] = pos
        mj.mj_kinematics(w.m,w.v)
        near = [(indices[(i,j)],float(gap)) for i,j,gap in w.contacts() if w.isbox[i] and w.isbox[j]]
        require(not w.v.warning.number.any() and np.linalg.norm(w.v.body("article").xpos-arrays["item"][k]) <= .0005)
        require(all(a[0] < b[0] for a,b in zip(near,near[1:])))
        for idx,gap in near:
            require(np.isfinite(gap) and gap < BAND)
            ordered[k,idx] = gap
        pose[k,:,0] = w.v.geom_xpos[w.boxes]
        pose[k,:,1:] = w.v.geom_xmat[w.boxes].reshape(-1,3,3).transpose(0,2,1)
    elapsed = time.perf_counter()-start
    d = dict(pose=pose,first=w.box_i.astype(np.int32),second=w.box_j.astype(np.int32),
             size=w.box_size,radius=np.linalg.norm(w.box_size,axis=1),near=(ordered < BAND).astype(np.uint8))
    box_data.validate(d)
    ref = distances(exact,d)
    if not np.array_equal(ref,ordered):
        f,j = np.unravel_index(np.abs(ref-ordered).argmax(),ordered.shape)
        raise RuntimeError(f"Native distance mismatch in frame {f}, pair {j}, "
                           f"{ref[f,j]} vs {ordered[f,j]}, {compare(ordered,ref)}")
    # No article or self pairs in this descriptive room summary. Keep all pairs in the comparator.
    room = ((w.robot[w.box_a] & w.static[w.box_b]) | (w.robot[w.box_b] & w.static[w.box_a]))
    idx = np.flatnonzero(room)
    require(len(idx) > 0)
    frame,local = np.unravel_index(ordered[:,idx].argmin(),(n,len(idx)))
    pair = pairs[idx[local]]
    distance = float(ordered[frame,idx[local]])
    nearest = None if distance == BAND else dict(frame=int(frame),gap_mm=1000.*distance,
            names=[w.names[i] for i in pair])
    OUT.mkdir(mode=0o700,exist_ok=True)
    path = OUT/"poses.npz"
    with path.open("xb") as f:
        np.savez(f,**d,reference=ordered,room=room.astype(np.int32))
    meta = dict(batch=OUT.name,frames=n,boxes=len(w.boxes),pairs=len(pairs),near=int(d["near"].sum()),
                room_pairs=int(room.sum()),room_frames=int((ordered[:,idx] < BAND).any(axis=1).sum()),
                closest_room=nearest,source=old["name"],tape=old["tape"]["sha256"],
                binding=old["binding"]["assets"],fable=old["source"]["subset"],sha256=sha(read(path)),
                native_sha256=sha(ordered.tobytes()),kinematics_and_contacts_s=elapsed)
    save(OUT/"input.json",meta)
    print(json.dumps(meta,sort_keys=True,allow_nan=False))


if __name__ == "__main__":
    require(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15
            and os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.prefix) == ROOT/".venv")
    if len(sys.argv) == 1:
        cool.MODULES += ("cx.trajectory_boxes",)
        sys.argv[1:] = ["--light","cx.trajectory_boxes","prepare"]
        cool.main()
    else:
        require(sys.argv[1:] == ["prepare"])
        prepare()
