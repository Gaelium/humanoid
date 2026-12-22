"""Batched forward kinematics and side-panel clearance from whole recovery commands."""
import json
import os
import time

from .co_run import require
require(os.environ.get("CX_GPU_GUARDED") == "1" and os.environ.get("CUDA_VISIBLE_DEVICES") == "0")

import numpy as np
import warp as wp

from . import box_data, trajectory_boxes, trajectory_warp, watch_routes
from .co_report import read
from .reference import sha


@wp.func
def axis_gap(t: wp.vec3d, v: wp.vec3d, h: wp.float64, box: wp.vec3d, iters: int):
    """Signed distance from a finite segment to an axis-aligned box in its local frame."""
    zero = wp.float64(0.)
    worst = wp.float64(-1.e10)
    for k in range(3):
        worst = wp.max(worst,wp.abs(t[k])-box[k]-h*wp.abs(v[k]))
        # The remaining facet normals of the box swept along the axis are cross products.
        i = (k+1)%3
        j = (k+2)%3
        length = wp.sqrt(v[i]*v[i]+v[j]*v[j])
        if length > zero:
            d = wp.abs(t[i]*v[j]-t[j]*v[i])-box[i]*wp.abs(v[j])-box[j]*wp.abs(v[i])
            worst = wp.max(worst,d/length)
    if worst <= zero:
        return worst
    # Outside, minimize squared distance along the segment. The derivative is monotone.
    lo = -h
    hi = h
    for step in range(iters):
        s = (lo+hi)*wp.float64(.5)
        x = t+s*v
        derivative = wp.float64(0.)
        for i in range(3):
            derivative += v[i]*(x[i]-wp.clamp(x[i],-box[i],box[i]))
        if derivative <= zero:
            lo = s
        else:
            hi = s
    return wp.sqrt(trajectory_warp.point_box(t+lo*v,box))


@wp.kernel
def arm_panels(pose: wp.array3d(dtype=wp.vec3d),size: wp.array(dtype=wp.vec3d),
               panel: wp.array(dtype=int),capsule: wp.array(dtype=int),band: wp.float64,
               pad: wp.float64,iters: int,distance: wp.array2d(dtype=wp.float64),
               nearest: wp.array(dtype=wp.float64)):
    k,p = wp.tid()
    i = panel[p]
    j = capsule[p]
    inv = wp.matrix_from_rows(pose[k,i,1],pose[k,i,2],pose[k,i,3])
    t = inv*(pose[k,j,0]-pose[k,i,0])
    v = inv*pose[k,j,3]
    h = size[j][1]
    r = size[j][0]
    distance[k,p] = band
    for a in range(3):
        if wp.abs(t[a]) > size[i][a]+h*wp.abs(v[a])+r+band+pad:
            return
    value = wp.min(band,axis_gap(t,v,h,size[i],iters)-r)
    distance[k,p] = value
    wp.atomic_min(nearest,k,value)


@wp.func
def vec(q: wp.array2d(dtype=wp.float64), f: int, k: int):
    return wp.vec3d(q[f,k],q[f,k+1],q[f,k+2])


@wp.kernel
def forward(q: wp.array2d(dtype=wp.float64), body: wp.array2d(dtype=int),
            joints: wp.array2d(dtype=int), offset: wp.array(dtype=wp.vec3d),
            axis: wp.array(dtype=wp.vec3d), zero: wp.array(dtype=wp.float64),
            bp: wp.array(dtype=wp.vec3d), br: wp.array(dtype=wp.mat33d),
            links: wp.array(dtype=int), gp: wp.array(dtype=wp.vec3d),
            gr: wp.array(dtype=wp.mat33d), pose: wp.array3d(dtype=wp.vec3d)):
    f,g = wp.tid()
    # Compose the transform from the box back up to the root, including joint anchors.
    p = gp[g]
    rot = gr[g]
    node = links[g]
    while node > 0:
        addr = body[node,1]
        count = body[node,2]
        absolute = int(0)
        for k in range(count):
            j = addr+count-1-k
            kind = joints[j,0]
            a = joints[j,1]
            if kind == 0:
                base = wp.quat_to_matrix(wp.quatd(q[f,a+4],q[f,a+5],q[f,a+6],q[f,a+3]))
                p = vec(q,f,a)+base*p
                rot = base*rot
                absolute = 1
            elif kind == 2:
                p = p+axis[j]*(q[f,a]-zero[a])
            else:
                turn = wp.quat_to_matrix(wp.quat_from_axis_angle(axis[j],q[f,a]-zero[a]))
                p = turn*(p-offset[j])+offset[j]
                rot = turn*rot
        if absolute == 0:
            p = bp[node]+br[node]*p
            rot = br[node]*rot
        node = body[node,0]
    pose[f,g,0] = p
    local = wp.transpose(rot)
    for i in range(3):
        pose[f,g,i+1] = local[i]


class Sweep(trajectory_warp.Path):
    def __init__(self,d,dev):
        def load(name,dtype):
            return wp.array(np.ascontiguousarray(d[name]),dtype=dtype,device=dev)
        self.q = load("q",wp.float64)
        self.panel = load("panel",int)
        self.capsule = load("capsule",int)
        self.limbs = wp.empty(d["limbs"].shape,dtype=wp.float64,device=dev)
        self.closest_arm = wp.empty(len(d["q"]),dtype=wp.float64,device=dev)
        self.tree = [load(key,t) for key,t in zip(
            ("body","joints","offset","axis","zero","bp","br","links","gp","gr"),
            (int,int,wp.vec3d,wp.vec3d,wp.float64,wp.vec3d,wp.mat33d,int,wp.vec3d,wp.mat33d),strict=True)]
        # Leave all recorded poses and distances on the host for independent validation.
        geometry = dict(d,pose=np.zeros_like(d["pose"]))
        super().__init__(geometry,np.ones_like(d["first"]),dev)

    def compute(self):
        wp.launch(forward,(self.q.shape[0],self.tree[7].shape[0]),
                  inputs=[self.q,*self.tree,self.shapes],device=self.dev)
        super().compute()
        self.closest_arm.fill_(watch_routes.BAND)
        wp.launch(arm_panels,self.limbs.shape,inputs=[self.shapes,self.geometry[0],self.panel,self.capsule,
                  watch_routes.BAND,box_data.PAD,56,self.limbs,self.closest_arm],device=self.dev)

    def measure(self,q):
        start = time.time()
        tic = time.perf_counter()
        self.q.assign(q)
        wp.record_event(self.events[0])
        wp.capture_launch(self.graph)
        wp.record_event(self.events[1])
        wp.synchronize_device(self.dev)
        result = np.stack((self.nearest.numpy(),self.closest_arm.numpy()))
        elapsed = time.perf_counter()-tic
        return result,dict(start=start,stop=time.time(),seconds=elapsed,
                           event_s=wp.get_event_elapsed_time(*self.events)*.001)

    def check(self,d,nearest):
        p,gaps,mask = self.shapes.numpy(),self.gaps.numpy(),self.keep.numpy()
        ref = d["reference"]
        require(p.shape == d["pose"].shape and np.isfinite(p).all())
        xyz = float(np.abs(p-d["pose"]).max())
        table = trajectory_boxes.compare(ref,gaps)
        limbs = self.limbs.numpy()
        arms = trajectory_boxes.compare(d["limbs"],limbs)
        worst = trajectory_boxes.compare(np.stack((ref.min(axis=1),d["limbs"].min(axis=1))),nearest)
        near = sum(int(np.count_nonzero((a < watch_routes.NEAR) != (b < watch_routes.NEAR)))
                   for a,b in ((ref,gaps),(d["limbs"],limbs)))
        missed = int(np.count_nonzero((ref < watch_routes.BAND) & (mask == 0)))
        missed += int(np.count_nonzero((d["limbs"] < watch_routes.BAND) & (limbs == watch_routes.BAND)))
        return dict(xyz=xyz,table=table,arms=arms,closest=worst,missed=missed,changed_near=near,
                    digest=sha(p.tobytes()+gaps.tobytes()+limbs.tobytes()+nearest.tobytes()),
                    passed=xyz <= trajectory_boxes.EPS and table["passed"] and worst["passed"]
                    and arms["passed"] and not near and not missed)


def compare_program(entry,meter):
    p = watch_routes.OUT/(entry["name"]+".npz")
    require(p.parent == watch_routes.OUT and sha(read(p)) == entry["data"])
    with np.load(p,allow_pickle=False) as z:
        d = dict(z)
    box_data.validate({k:d[k] for k in ("pose","first","second","near","size","radius")})
    watch_routes.validate(d)
    meter.check(2048)
    sweep = Sweep(d,meter.dev)
    rows,checks = [],[]
    for turn in range(4):
        meter.check(2048)
        nearest,row = sweep.measure(d["q"])
        checks.append(sweep.check(d,nearest))
        if turn:
            rows.append(row)
    repeat = len({r["digest"] for r in checks}) == 1
    nearest = nearest.min(axis=0)
    return dict(name=entry["name"],sha256=entry["data"],rows=rows,check=checks[0],repeat=repeat,
                agreement=repeat and all(r["passed"] for r in checks),frames=len(d["q"]),
                pairs=d["reference"].size+d["limbs"].size,box_pairs=d["reference"].size,
                capsule_pairs=d["limbs"].size,closest_mm=1000.*float(nearest.min()),
                near_frames=int(np.sum(nearest < watch_routes.NEAR)),penetrating=int(np.sum(nearest < 0.)))


def run(folder):
    from robot.telemetry import Meter
    meter = Meter(2048)
    raw = read(watch_routes.OUT/"input.json")
    meta = json.loads(raw)
    require(meta["batch"] == watch_routes.OUT.name and len(meta["cases"]) == 20)
    distinct,aliases = {},{}
    for entry in meta["programs"].values():
        digest = entry.get("data")
        if digest is None:
            continue
        if digest in distinct:
            p = watch_routes.OUT/(entry["name"]+".npz")
            require(p.parent == watch_routes.OUT and sha(read(p)) == digest
                    and entry["path"] == distinct[digest]["path"])
            aliases[entry["name"]] = distinct[digest]["name"]
        else:
            distinct[digest] = entry
    programs = [compare_program(p,meter) for p in distinct.values()]
    rows = [r for p in programs for r in p["rows"]]
    require(len(rows) == 3*len(programs) > 0)
    unique = sum(p["pairs"] for p in programs)
    agreed = all(p["agreement"] for p in programs)
    return dict(batch=meta["batch"],source=sha(raw),programs=programs,aliases=aliases,
                frames=sum(p["frames"] for p in programs),unit="commanded pose and side pair evaluations",
                unique=unique,steps=3*unique,agreement=agreed,additional_task_rows=0,
                start=rows[0]["start"],stop=rows[-1]["stop"],gpu_work_s=sum(r["seconds"] for r in rows))
