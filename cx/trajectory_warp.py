"""Double-precision ordered box contacts and room clearance for a batch of robot poses."""
import json
import os
from statistics import median
import time

from .co_run import require
require(os.environ.get("CX_GPU_GUARDED") == "1" and os.environ.get("CUDA_VISIBLE_DEVICES") == "0")

import numpy as np
import warp as wp

from . import box_data, box_device, box_warp, frozen, trajectory_boxes as control
from .box_native import BAND, PAD
from .co_report import read
from .reference import sha


@wp.func
def corner(size: wp.vec3d, code: int):
    p = wp.vec3d()
    for axis in range(3):
        p[axis] = wp.float64(((code >> axis) & 1)*2-1)*size[axis]
    return p


@wp.func
def point_box(q: wp.vec3d, size: wp.vec3d):
    d = wp.vec3d()
    for k in range(3):
        d[k] = wp.max(wp.abs(q[k])-size[k],wp.float64(0.))
    return wp.dot(d,d)


@wp.func
def edge(size: wp.vec3d, index: int):
    # Enumerate the four corners with the edge's starting coordinate negative.
    axis = index//4
    other = index%4
    code = (other & ((1 << axis)-1)) + ((other >> axis) << (axis+1))
    u = wp.vec3d()
    u[axis] = wp.float64(2.)*size[axis]
    return corner(size,code),u


@wp.func
def segment_squared(r: wp.vec3d,u: wp.vec3d,v: wp.vec3d):
    a = wp.dot(u,u)
    e = wp.dot(v,v)
    b = wp.dot(u,v)
    c = wp.dot(u,r)
    f = wp.dot(v,r)
    den = a*e-b*b
    zero = wp.float64(0.)
    one = wp.float64(1.)
    s = wp.float64(0.)
    if den > wp.float64(1.e-14):
        s = wp.clamp((b*f-c*e)/den,zero,one)
    t = (b*s+f)/e
    if t < zero:
        s = wp.clamp(-c/a,zero,one)
    elif t > one:
        s = wp.clamp((b-c)/a,zero,one)
    d = r+s*u-wp.clamp(t,zero,one)*v
    return wp.dot(d,d)


@wp.func
def gap(t: wp.vec3d,R: wp.mat33d,a: wp.vec3d,b: wp.vec3d,limit: wp.float64,edges: int):
    # Coordinates in A. Preserve Fable's face overlap metric for intersections.
    ab = wp.mat33d()
    for i in range(3):
        for j in range(3):
            ab[i,j] = wp.abs(R[i,j])+wp.float64(1.e-12)
    tr = wp.transpose(R)
    tb = tr*t
    ra = a+ab*b
    rb = b+wp.transpose(ab)*a
    worst = wp.float64(-1.e20)
    for i in range(3):
        worst = wp.max(worst,wp.max(wp.abs(t[i])-ra[i],wp.abs(tb[i])-rb[i]))
    if worst >= limit:
        return limit
    zero = wp.float64(0.)
    apart = int(worst > zero)
    if apart == 0:
        for i in range(3):
            m = (i+1)%3
            n = (i+2)%3
            for j in range(3):
                u = (j+1)%3
                v = (j+2)%3
                reach = a[m]*ab[n,j]+a[n]*ab[m,j]+b[u]*ab[i,v]+b[v]*ab[i,u]
                if wp.abs(t[n]*R[m,j]-t[m]*R[n,j])-reach > wp.float64(1.e-12):
                    apart = 1
    if apart == 0:
        return worst
    upper = wp.float64(1.e30)
    for c in range(8):
        x = point_box(tr*(corner(a,c)-t),b)
        y = point_box(t+R*corner(b,c),a)
        upper = wp.min(upper,wp.min(x,y))
    # Only crossed edges can reduce the best vertex-to-face bound.
    if wp.sqrt(upper)-wp.max(worst,zero) > wp.float64(1.e-9):
        for k in range(edges):
            p,du = edge(a,k)
            for l in range(edges):
                q,dv = edge(b,l)
                upper = wp.min(upper,segment_squared(p-(t+R*q),du,R*dv))
    return wp.min(wp.sqrt(upper),limit)


@wp.kernel
def contacts(pose: wp.array3d(dtype=wp.vec3d),size: wp.array(dtype=wp.vec3d),
             first: wp.array(dtype=int), second: wp.array(dtype=int), room: wp.array(dtype=int),
             keep: wp.array2d(dtype=int), limit: wp.float64, edges: int,
             distance: wp.array2d(dtype=wp.float64), nearest: wp.array(dtype=wp.float64)):
    k,p = wp.tid()
    distance[k,p] = limit
    if keep[k,p] == 0:
        return
    i = first[p]
    j = second[p]
    inv = wp.matrix_from_rows(pose[k,i,1],pose[k,i,2],pose[k,i,3])
    rot = wp.matrix_from_cols(pose[k,j,1],pose[k,j,2],pose[k,j,3])
    value = gap(inv*(pose[k,j,0]-pose[k,i,0]),inv*rot,size[i],size[j],limit,edges)
    distance[k,p] = value
    if room[p] != 0:
        wp.atomic_min(nearest,k,value)


class Path:
    def __init__(self,d,room,dev):
        self.dev = dev
        self.geometry = box_device.geometry(wp,d,dev)
        self.shapes = wp.array(d["pose"],dtype=wp.vec3d,device=dev)
        self.room = wp.array(room,dtype=int,device=dev)
        self.keep = wp.empty(d["near"].shape,dtype=int,device=dev)
        self.gaps = wp.empty(self.keep.shape,dtype=wp.float64,device=dev)
        self.nearest = wp.empty(len(d["pose"]),dtype=wp.float64,device=dev)
        self.events = [wp.Event(enable_timing=True) for _ in range(2)]
        self.compute()
        wp.synchronize_device(dev)
        with wp.ScopedCapture() as cap:
            self.compute()
        self.graph = cap.graph

    def compute(self):
        size,_,a,b = self.geometry
        self.nearest.fill_(BAND)
        wp.launch(box_warp.classify,self.keep.shape,inputs=[self.shapes,*self.geometry,BAND+PAD,self.keep],
                  device=self.dev)
        wp.launch(contacts,self.keep.shape,inputs=[self.shapes,size,a,b,self.room,self.keep,BAND,12,
                                                  self.gaps,self.nearest],device=self.dev)

    def evaluate(self,pose):
        self.shapes.assign(pose)
        wp.record_event(self.events[0])
        wp.capture_launch(self.graph)
        wp.record_event(self.events[1])
        wp.synchronize_device(self.dev)
        return self.gaps.numpy(),self.nearest.numpy(),wp.get_event_elapsed_time(*self.events)*.001


def check(plan,arrays,ref,room):
    result,nearest,_ = plan.evaluate(arrays["pose"])
    mask = plan.keep.numpy()
    status = control.compare(ref,result)
    status.update(room=control.compare(ref[:,room > 0].min(axis=1),nearest))
    status.update(omitted=int(np.sum((ref < BAND) & (mask == 0))),retained=int(mask.sum()))
    return status

def run(folder):
    """Compare a fixed model's poses, including transfers and the full ordered distance result."""
    from robot.telemetry import Meter
    t0 = time.perf_counter()
    meter = Meter(2048)
    base = control.OUT
    meta = json.loads(read(base/"input.json"))
    require(meta["batch"] == "cxroute02" and meta["source"] == "join0i" and meta["frames"] == 348
            and sha(read(base/"poses.npz")) == meta["sha256"] and frozen.activate() == meta["fable"])
    from fable import exact
    with np.load(base/"poses.npz",allow_pickle=False) as z:
        d = dict(z)
    ref,room = d.pop("reference"),d.pop("room")
    box_data.validate(d)
    require(sha(ref.tobytes()) == meta["native_sha256"] and room.shape == d["first"].shape
            and np.all((room == 0) | (room == 1)) and room.sum() == meta["room_pairs"]
            and np.array_equal(d["near"],ref < BAND))
    # Boundary stress plus skew, nonparallel edges with centers close to the band.
    panel = control.stress()
    reference = control.distances(exact,panel)
    mask = np.ones_like(panel["first"])
    checks = [check(Path(panel,mask,meter.dev),panel,reference,mask)]
    meter.check()
    plan = Path(d,room,meter.dev)
    checks.append(check(plan,d,ref,room))
    require(np.array_equal(ref,control.distances(exact,d)))
    warm = time.perf_counter()-t0
    runs,controls = [],[]
    status = []
    for k in range(8):
        for gpu in ((False,True) if k%2 else (True,False)):
            meter.check()
            start = time.time()
            cost = time.process_time()
            tick = time.perf_counter()
            if gpu:
                result,nearest,event = plan.evaluate(d["pose"])
            else:
                result = control.distances(exact,d)
                nearest,event = result[:,room > 0].min(axis=1),None
            elapsed = time.perf_counter()-tick
            cpu = time.process_time()-cost
            stop = time.time()
            row = dict(start=start,stop=stop,seconds=elapsed,cpu_s=cpu,event_s=event,
                       digest=sha(result.tobytes()+nearest.tobytes()))
            if gpu:
                status.append(control.compare(ref,result))
                status.append(control.compare(ref[:,room > 0].min(axis=1),nearest))
                runs.append(row)
            else:
                require(np.array_equal(result,ref))
                controls.append(row)
    repeat = len({r["digest"] for r in runs}) == 1
    agreed = (repeat and all(c["passed"] and c["room"]["passed"] and not c["omitted"] for c in checks)
              and all(c["passed"] for c in status))
    return dict(batch=meta["batch"],input=meta,checks=checks,setup_s=warm,agreement=agreed,
                repeat=repeat,steps=ref.size*len(runs),unique=ref.size,unit="ordered box pair evaluations",
                start=runs[0]["start"],stop=runs[-1]["stop"],gpu_work_s=sum(r["seconds"] for r in runs),
                gpu=runs,control=controls,additional_task_rows=0,
                speed=median(r["seconds"] for r in controls)/median(r["seconds"] for r in runs),
                repeated_checks=status)
