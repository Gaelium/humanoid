"""Batched inverse kinematics, full rigid transforms and open-grip scoring on one GPU."""
import os
import time

from .co_run import require
require(os.environ.get("CX_GPU_GUARDED") == "1" and os.environ.get("CUDA_VISIBLE_DEVICES") == "0")

import numpy as np
import warp as wp

from . import grasp_order as order, ik_bench, ik_warp, trajectory_boxes, trajectory_warp, watch_warp
from .co_report import read
from .reference import sha


@wp.kernel
def posture(q: wp.array3d(dtype=wp.float64), stow: wp.array(dtype=wp.float64),
            addr: wp.array2d(dtype=int), length: wp.float64, opening: wp.array(dtype=wp.float64),
            whole: wp.array2d(dtype=wp.float64)):
    i = wp.tid()
    group = i%4
    arm = group//2
    grip = i//4
    for j in range(stow.shape[0]):
        whole[i,j] = stow[j]
    for j in range(6):
        whole[i,addr[arm,j]] = q[group,grip*4,j]
    for j in range(6,8):
        whole[i,addr[arm,j]] = wp.float64(.5)*opening[grip]
    whole[i,addr[arm,8]] = length-q[group,grip*4,0]


@wp.kernel
def rank(margin: wp.array2d(dtype=wp.float64), gap: wp.array2d(dtype=wp.float64),
         roles: wp.array2d(dtype=int), wide: wp.float64, close: wp.float64,
         hand: wp.float64, tip: wp.float64, tiers: wp.array(dtype=int)):
    i,j = wp.tid()
    code = roles[(i%4)//2,j]
    d = gap[i,j]
    if code == 1 and d < wide:
        vote = int(1)
        if d < close:
            vote = 3
        wp.atomic_max(tiers,i,vote)
    if (code == 2 and d < hand) or (code == 3 and d < tip):
        wp.atomic_max(tiers,i,3)
    if j < 4 and margin[i%4,(i//4)*4+j] < wp.float64(0.):
        if j == 0 or j == 3:
            wp.atomic_max(tiers,i,3)
        else:
            wp.atomic_max(tiers,i,2)


@wp.kernel
def choose(scores: wp.array(dtype=int), output: wp.array(dtype=int)):
    i = wp.tid()
    best = int(3)
    for j in range(4):
        best = wp.min(best,scores[i*4+j])
    output[i] = best


class Order(trajectory_warp.Path):
    def __init__(self,a,dev):
        def load(key,t):
            return wp.array(np.ascontiguousarray(a[key]),dtype=t,device=dev)
        self.ik = ik_warp.Screen(a)
        self.segments = np.repeat(np.arange(self.ik.k,dtype=np.int32),4)
        self.n = 4*self.ik.k
        self.zero = load("template",wp.float64)
        self.counter = float(a["counter"][0])
        self.opening = load("opening",wp.float64)
        self.address = load("addr",int)
        self.roles = load("roles",int)
        self.q = wp.empty((self.n,len(a["template"])),dtype=wp.float64,device=dev)
        self.tiers = wp.empty(self.n,dtype=int,device=dev)
        self.best = wp.empty(self.ik.k,dtype=int,device=dev)
        self.tree = [load(k,t) for k,t in zip(
            ("body","joints","offset","axis","zero","bp","br","links","gp","gr"),
            (int,int,wp.vec3d,wp.vec3d,wp.float64,wp.vec3d,wp.mat33d,int,wp.vec3d,wp.mat33d),strict=True)]
        self.upload(a)
        geometry = dict(a,pose=np.zeros((self.n,len(a["size"]),4,3)),
                        near=np.empty((self.n,len(a["first"])),np.uint8))
        super().__init__(geometry,np.zeros(len(a["first"]),np.int32),dev)

    def upload(self,a):
        self.ik.stations.assign(a["stations"])
        self.ik.arms.assign(a["geometry"])
        self.ik.segment.assign(self.segments)
        self.zero.assign(a["template"])
        self.opening.assign(a["opening"])

    def compute(self):
        ik = self.ik
        ik.minimum.fill_(np.inf)
        self.tiers.zero_()
        wp.launch(ik_warp.evaluate,(4,self.n),inputs=[ik.stations,ik.arms,ik.segment,np.pi,1,
                  ik.joints,ik.margins,ik.minimum],device=self.dev)
        wp.launch(posture,self.n,inputs=[ik.joints,self.zero,self.address,self.counter,self.opening,self.q],
                  device=self.dev)
        wp.launch(watch_warp.forward,(self.n,self.tree[7].shape[0]),inputs=[self.q,*self.tree,self.shapes],
                  device=self.dev)
        super().compute()
        wp.launch(rank,self.gaps.shape,inputs=[ik.margins,self.gaps,self.roles,order.NORMAL,order.NEAR,
                  order.GRASP,order.ENTER,self.tiers],device=self.dev)
        wp.launch(choose,ik.k,inputs=[self.tiers,self.best],device=self.dev)

    def select(self,a):
        start = time.perf_counter()
        self.upload(a)
        wp.record_event(self.events[0])
        wp.capture_launch(self.graph)
        wp.record_event(self.events[1])
        wp.synchronize_device(self.dev)
        values = self.best.numpy()
        indices = order.permutation(values)
        return values,indices,time.perf_counter()-start,wp.get_event_elapsed_time(*self.events)*.001

    def check(self,ref,values):
        k = ("joints","margin","minimum")
        obs = dict(joints=self.ik.joints.numpy(),margin=self.ik.margins.numpy(),minimum=self.ik.minimum.numpy())
        ik = ik_bench.compare({name:ref[name] for name in k},obs)
        pose,gaps = self.shapes.numpy(),self.gaps.numpy()
        dist = trajectory_boxes.compare(ref["dist"],gaps)
        omitted = int(np.count_nonzero((ref["dist"] < order.BAND) & (self.keep.numpy() == 0)))
        xyz = float(np.abs(pose-ref["pose"]).max())
        same = np.array_equal(values,ref["ranks"])
        return dict(ik=ik,boxes=dist,transform=xyz,omitted=omitted,equal=same,
                    passed=same and not omitted and ik["passed"] and dist["passed"] and xyz <= trajectory_boxes.EPS,
                    digest=sha(b"".join(x.tobytes() for x in (*obs.values(),pose,gaps,values))))


def evaluate(item,meter):
    path = order.OUT/(item["name"]+".npz")
    require(sha(read(path)) == item["sha256"])
    with np.load(path,allow_pickle=False) as data:
        a = {k:data[k] for k in data.files if not k.startswith("ref_")}
        ref = {k[4:]:data[k] for k in data.files if k.startswith("ref_")}
    order.validate(a)
    meter.check(2048)
    t0 = time.perf_counter()
    engine = Order(a,meter.dev)
    setup_s = time.perf_counter()-t0
    meter.check(2048)
    start = time.time()
    scores,indices,elapsed,event = engine.select(a)
    stop = time.time()
    check = engine.check(ref,scores)
    meter.check(2048)
    repeat,second,_,_ = engine.select(a)
    stable = np.array_equal(second,indices) and engine.check(ref,repeat) == check
    require(len(indices) == item["grasps"] and engine.gaps.size == item["pairs"])
    return dict(name=item["name"],start=start,stop=stop,setup_s=setup_s,selection_s=elapsed,event_s=event,
                check=check,repeat=stable,agreement=stable and check["passed"],labels=item["labels"],
                counts=np.bincount(scores,minlength=4).tolist(),order=indices.tolist(),ik=4*engine.n,
                pairs=engine.gaps.size)


def run(folder):
    from robot.telemetry import Meter
    meter = Meter(2048)
    inputs,digest = order.fixture()
    rows = [evaluate(item,meter) for item in inputs]
    meter.check(2048)
    return dict(batch=order.OUT.name,control=digest,rows=rows,start=rows[0]["start"],stop=rows[-1]["stop"],
                steps=sum(len(r["order"])*4 for r in rows),unit="grasp and arm branch proposals",
                gpu_work_s=sum(r["selection_s"] for r in rows),agreement=all(r["agreement"] for r in rows),
                ik=sum(r["ik"] for r in rows),boxes=sum(r["pairs"] for r in rows),additional_task_rows=0)
