"""Predict command sensitivity in a single deterministic CUDA batch."""
from copy import copy
import os
from statistics import median
import time

from .co_run import require
require(os.environ.get("CX_GPU_GUARDED") == "1" and os.environ.get("CUDA_VISIBLE_DEVICES") == "0")

import mujoco as mj
import mujoco_warp as mw
import numpy as np
import warp as wp

from robot.telemetry import Meter
from . import delay,plate_batch,plate_warp,rigid,rigid_warp
from .co_report import read
from .reference import sha


@wp.kernel
def features(q: wp.array2d(dtype=float),v: wp.array2d(dtype=float),
             centers: wp.array2d(dtype=wp.vec3),pads: wp.array(dtype=int),qo: int,vo: int,
             result: wp.array2d(dtype=wp.float64)):
    i = wp.tid()
    for a in range(7):
        result[i,a] = wp.float64(q[i,qo+a])
    for b in range(4):
        p = centers[i,pads[b]]
        for c in range(3):
            result[i,7+b*3+c] = wp.float64(p[c])
    for t in range(6):
        result[i,19+t] = wp.float64(v[i,vo+t])


@wp.func
def offset(y: wp.array2d(dtype=wp.float64),a: int,b: int,k: int):
    x = y[a,k]-y[b,k]
    v = y[a,k+1]-y[b,k+1]
    z = y[a,k+2]-y[b,k+2]
    return wp.sqrt(x*x+v*v+z*z)


@wp.kernel
def compare(y: wp.array2d(dtype=wp.float64),pair: wp.array2d(dtype=int),
            veto: wp.array(dtype=int),lim: wp.array(dtype=wp.float64),
            result: wp.array2d(dtype=wp.float64),high: wp.array(dtype=int)):
    j = wp.tid()
    a,b = pair[j,0],pair[j,1]
    dot = wp.float64(0.)
    aa = wp.float64(0.)
    bb = wp.float64(0.)
    for k in range(3,7):
        dot += y[a,k]*y[b,k]
        aa += y[a,k]*y[a,k]
        bb += y[b,k]*y[b,k]
    if aa < wp.float64(.9) or bb < wp.float64(.9):
        wp.atomic_max(high,0,1)
        return
    d = wp.min(wp.abs(dot)/(wp.sqrt(aa)*wp.sqrt(bb)),wp.float64(1.))
    angle = wp.float64(360.)/wp.float64(3.141592653589793)*wp.acos(d)
    rho = wp.max(offset(y,a,b,0)*wp.float64(1000.)/lim[0],angle/lim[1])
    for p in range(4):
        rho = wp.max(rho,offset(y,a,b,7+3*p)*wp.float64(1000.)/lim[2])
    rho = wp.max(rho,offset(y,a,b,19)/lim[3])
    rho = wp.max(rho,offset(y,a,b,22)/lim[4])
    flags = veto[a]|veto[b]
    if (rho >= wp.float64(.9) and rho <= wp.float64(1.1)) or pair[j,2] != 0:
        flags = flags|4
    result[j,0] = wp.float64(int(rho > wp.float64(1.)))
    result[j,1] = rho
    result[j,2] = wp.float64(flags)
    if not wp.isfinite(rho):
        wp.atomic_max(high,0,1)


class Lag:
    """Capture only the audited loop. Keep all graph memory and input mapping for reuse."""
    def __init__(self,m,streams,now,late):
        n = self.n = len(streams["ctrl"])
        self.meter = Meter(2048)
        dev = self.dev = self.meter.dev
        self.streams = streams
        require(0 < n <= 913 and mj.__version__ == "4.1.0" and not mj.mj_isSparse(m)
                and m.opt.jacobian == mj.mjtJacobian.mjJAC_AUTO)
        dense = copy(m)
        dense.opt.jacobian = mj.mjtJacobian.mjJAC_DENSE
        model = self.model = mw.put_model(dense)
        require(not model.is_sparse and m.opt.jacobian == mj.mjtJacobian.mjJAC_AUTO)
        model.opt.deterministic = int(mw.DeterminismType.ALL)
        d = self.d = mw.put_data(dense,mj.MjData(dense),nworld=n,nconmax=192,njmax=160)
        require(all(getattr(d,k).device == dev for k in streams))
        self.step = wp.zeros(1,dtype=int,device=dev)
        self.again = wp.zeros(1,dtype=int,device=dev)
        self.high = wp.zeros(4,dtype=int,device=dev)
        self.counts = wp.zeros((rigid.STEPS,n,3),dtype=int,device=dev)
        self.speeds = wp.zeros((rigid.STEPS,n,6),device=dev)
        self.details = wp.zeros((rigid.STEPS,n,32,27),device=dev)
        self.veto = wp.zeros(n,dtype=int,device=dev)
        self.body = wp.array(m.geom_bodyid,dtype=int,device=dev)
        self.fixed = wp.array((m.body_weldid[m.geom_bodyid] == 0).astype(np.int32),dtype=int,device=dev)
        self.pads = wp.array(np.array([m.geom(k).id for k in rigid.PADS],np.int32),dtype=int,device=dev)
        fields = ["plate_mm","angle_deg","pad_mm","linear_m_s","angular_rad_s"]
        self.limits = wp.array(np.array([rigid.LIMITS[k] for k in fields]),dtype=wp.float64,device=dev)
        self.pair = wp.array(np.column_stack([now[1:],late,delay.aliases(streams,now,late)]).astype(np.int32),
                             dtype=int,device=dev)
        self.out = wp.empty((n,25),dtype=wp.float64,device=dev)
        self.responses = wp.empty((len(late),3),dtype=wp.float64,device=dev)
        self.events = [wp.Event(enable_timing=True) for _ in range(2)]
        c = d.contact
        vadr,qadr = int(m.joint("object").dofadr[0]),int(m.joint("object").qposadr[0])
        require(0 <= qadr <= m.nq-7 and 0 <= vadr <= m.nv-6)
        def step():
            mw.step(model,d)
            wp.launch(rigid_warp.audit,(n,max(m.nq,m.nv)),inputs=[
                      d.qpos,d.qvel,d.nefc,d.nacon,d.overflow,self.high],device=dev)
            wp.launch(plate_warp.sample,max(n,c.geom.shape[0]),inputs=[
                      self.step,d.qvel,vadr,d.nacon,c.worldid,c.geom,self.body,m.body("article").id,self.fixed,
                      d.xipos,c.dist,c.pos,c.frame,c.dim,c.efc_address,d.efc.force,c.adhesion,self.counts,
                      self.details,self.speeds,self.high],device=dev)
            wp.launch(plate_warp.advance,1,inputs=[self.step,self.again,rigid.STEPS],device=dev)
        def evaluate():
            mw.kinematics(model,d)
            wp.launch(plate_warp.transition,n,inputs=[self.counts,self.veto,1],device=dev)
            wp.launch(features,n,inputs=[d.qpos,d.qvel,d.geom_xpos,self.pads,qadr,vadr,self.out],device=dev)
            wp.launch(compare,len(late),inputs=[self.out,self.pair,self.veto,self.limits,
                      self.responses,self.high],device=dev)
        self.upload()
        step()
        evaluate()
        wp.synchronize_device(dev)
        self.check(1)
        reserve = 1984
        self.meter.check(2048+reserve)
        storage = wp.empty(reserve*2**20,dtype=wp.uint8,device=dev)
        self.scratch = plate_batch.IntervalScratch(storage)
        wp.synchronize_device(dev)
        self.meter.check(2048)
        with wp.ScopedAllocator(dev,self.scratch), wp.ScopedCapture() as cap:
            self.again.fill_(1)
            wp.capture_while(self.again,while_body=step)
            evaluate()
        self.graph = cap.graph
        self.meter.check(2048)

    def check(self,expected):
        summary = self.high.numpy()
        t = np.float32(0.)
        for _ in range(expected):
            t += np.float32(.00025)
        require(self.step.numpy()[0] == expected and not summary[0] and not summary[3]
                and 0 < summary[1] <= 144 and 0 < summary[2] <= 192*self.n
                and np.all(self.d.time.numpy() == t),"Invalid step, slot or time")
        return int(summary[1]),int(summary[2])

    def upload(self):
        mw.reset_data(self.model,self.d)
        for a in (self.high,self.step,self.counts,self.speeds,self.details):
            a.zero_()
        for key,x in self.streams.items():
            getattr(self.d,key).assign(x.astype(np.float32))

    def solve(self):
        self.meter.check(2048)
        started = time.time()
        start,cpu = time.perf_counter(),time.process_time()
        self.upload()
        wp.record_event(self.events[0])
        wp.capture_launch(self.graph)
        wp.record_event(self.events[1])
        wp.synchronize_device(self.dev)
        rows,contacts = self.check(rigid.STEPS)
        data = dict(q=self.d.qpos.numpy(),v=self.d.qvel.numpy(),device=self.out.numpy(),
                    counts=self.counts.numpy(),omega=self.speeds.numpy()[:,:,3:].copy(),
                    decisions=self.responses.numpy())
        elapsed,cost = time.perf_counter()-start,time.process_time()-cpu
        stop = time.time()
        event = wp.get_event_elapsed_time(*self.events)*.001
        self.meter.check(2048)
        require(0 < event <= elapsed and all(np.isfinite(v).all() for v in data.values()))
        hashes = {k:sha(v.tobytes()) for k,v in data.items()}
        return data,dict(start=started,stop=stop,elapsed_s=elapsed,cpu_s=cost,event_s=event,
                         clock=rigid.STEPS,contacts=contacts,constraints=rows,hashes=hashes)


def run(folder):
    setup = time.perf_counter()
    m,x,now,late,meta = delay.inputs()
    solve = Lag(m,x,now,late)
    seed,warm = solve.solve()
    setup_s = time.perf_counter()-setup
    del seed
    clocks = []
    start = time.time()
    for _ in range(rigid.REPS):
        last,c = solve.solve()
        clocks.append(c)
    stop = time.time()
    exact = all(c["hashes"] == warm["hashes"] for c in clocks)
    comparison,digests = delay.compare(m,x,now,late,meta,last)
    path = folder/"predictions.npz"
    with path.open("xb") as out:
        np.savez(out,**last)
    return dict(batch=delay.OUT.name,setup_s=setup_s,input=meta,start=start,stop=stop,
                steps=meta["worlds"]*rigid.STEPS*rigid.REPS,clocks=clocks,
                scratch_bytes=solve.scratch.used,reserved_bytes=solve.scratch.storage.capacity,
                bitwise_repeat=exact,warm=warm,comparison=comparison,cpu_refs=digests,
                median_s=median(c["elapsed_s"] for c in clocks),sha256=sha(read(path)),
                additional_task_rows=0,adopted=False)
