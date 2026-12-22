"""Parallel full-robot responses to a horizontal pulse before the first drive command."""
from copy import copy
import os
import time

from .co_run import require
require(os.environ.get("CX_GPU_GUARDED") == "1" and os.environ.get("CUDA_VISIBLE_DEVICES") == "0")

import mujoco as mj
import mujoco_warp as mw
import numpy as np
import warp as wp

from robot.telemetry import Meter
from . import plate_batch, rigid, rigid_warp, watch_pulse as control
from .reference import sha


@wp.kernel
def commands(step: wp.array(dtype=int), recorded: wp.array2d(dtype=float), loads: wp.array2d(dtype=float),
             inputs: wp.array(dtype=wp.vec3), article: int, length: int,
             ctrl: wp.array2d(dtype=float), applied: wp.array2d(dtype=float),
             external: wp.array2d(dtype=wp.spatial_vector), error: wp.array(dtype=int)):
    w,j = wp.tid()
    k = step[0]
    if k >= recorded.shape[0]:
        wp.atomic_max(error,0,1)
        return
    if j < ctrl.shape[1]:
        ctrl[w,j] = recorded[k,j]
    if j < applied.shape[1]:
        applied[w,j] = loads[k,j]
    if j == 0:
        f = wp.vec3()
        if k < length:
            f = inputs[w]
        external[w,article] = wp.spatial_vector(f[0],f[1],f[2],0.,0.,0.)


@wp.kernel
def contact(step: wp.array(dtype=int), count: wp.array(dtype=int), ids: wp.array(dtype=int),
            pair: wp.array(dtype=wp.vec2i), root: wp.array(dtype=int), robot: int, obj: int,
            hits: wp.array(dtype=int), error: wp.array(dtype=int)):
    j = wp.tid()
    if j >= count[0]:
        return
    w = ids[j]
    a = pair[j][0]
    b = pair[j][1]
    if w < 0 or w >= hits.shape[0] or a < 0 or a >= root.shape[0] or b < 0 or b >= root.shape[0]:
        wp.atomic_max(error,0,1)
        return
    if (root[a] == obj and root[b] == robot) or (root[b] == obj and root[a] == robot):
        wp.atomic_min(hits,w,step[0])


@wp.kernel
def sample(step: wp.array(dtype=int), stride: int, qadr: int, vadr: int,
           q: wp.array2d(dtype=float), v: wp.array2d(dtype=float),
           out: wp.array3d(dtype=float), pos: wp.array2d(dtype=float), vel: wp.array2d(dtype=float),
           error: wp.array(dtype=int)):
    w = wp.tid()
    if (step[0]+1)%stride != 0:
        return
    f = step[0]//stride
    if f >= out.shape[0]:
        wp.atomic_max(error,0,1)
        return
    for j in range(7):
        out[f,w,j] = q[w,qadr+j]
    for j in range(6):
        out[f,w,j+7] = v[w,vadr+j]
    if w < q.shape[1]:
        pos[f,w] = q[0,w]
    if w < v.shape[1]:
        vel[f,w] = v[0,w]


@wp.kernel
def count_step(step: wp.array(dtype=int), again: wp.array(dtype=int), stride: int):
    step[0] += 1
    again[0] = int((step[0]%stride) != 0)


class Disturbance:
    """One graph for a controller interval. Each launch advances all live worlds once."""
    def __init__(self,m,x,meter):
        dev = self.dev = meter.dev
        n = control.COUNT
        self.x = x
        self.meter = meter
        frames = self.frames = len(x["pos"])
        require(m.nq <= n and m.nv <= n and len(x["ctrl"]) == frames*rigid.STEPS)
        dense = copy(m)
        dense.opt.jacobian = mj.mjtJacobian.mjJAC_DENSE
        self.model = model = mw.put_model(dense)
        require(not model.is_sparse and m.opt.jacobian == mj.mjtJacobian.mjJAC_AUTO)
        model.opt.deterministic = int(mw.DeterminismType.ALL)
        self.d = d = mw.put_data(dense,mj.MjData(dense),nworld=n,nconmax=192,njmax=160)
        self.step = wp.zeros(1,dtype=int,device=dev)
        self.again = wp.zeros(1,dtype=int,device=dev)
        self.high = wp.zeros(4,dtype=int,device=dev)
        self.hits = wp.empty(n,dtype=int,device=dev)
        self.out = wp.empty((frames,n,13),dtype=float,device=dev)
        self.pos = wp.empty((frames,m.nq),dtype=float,device=dev)
        self.vel = wp.empty((frames,m.nv),dtype=float,device=dev)
        self.recorded = wp.empty(x["ctrl"].shape,dtype=float,device=dev)
        self.loads = wp.empty(x["loads"].shape,dtype=float,device=dev)
        self.force = wp.empty(n,dtype=wp.vec3,device=dev)
        self.root = wp.array(m.body_rootid[m.geom_bodyid],dtype=int,device=dev)
        self.events = [wp.Event(enable_timing=True) for _ in range(2)]
        obj,base = m.body("article").id,m.body("base").id
        qadr,vadr = int(m.joint("object").qposadr[0]),int(m.joint("object").dofadr[0])
        require(m.body_rootid[obj] == obj and m.body_rootid[base] == base
                and 0 <= qadr <= m.nq-7 and 0 <= vadr <= m.nv-6)
        def one():
            wp.launch(commands,(n,max(m.nv,m.nu)),inputs=[self.step,self.recorded,self.loads,self.force,
                      obj,control.PULSE*rigid.STEPS,d.ctrl,d.qfrc_applied,d.xfrc_applied,self.high],device=dev)
            mw.step(model,d)
            wp.launch(rigid_warp.audit,(n,max(m.nq,m.nv)),inputs=[
                      d.qpos,d.qvel,d.nefc,d.nacon,d.overflow,self.high],device=dev)
            wp.launch(contact,d.contact.geom.shape[0],inputs=[self.step,d.nacon,d.contact.worldid,
                      d.contact.geom,self.root,base,obj,self.hits,self.high],device=dev)
            wp.launch(sample,n,inputs=[self.step,rigid.STEPS,qadr,vadr,d.qpos,d.qvel,
                      self.out,self.pos,self.vel,self.high],device=dev)
            wp.launch(count_step,1,inputs=[self.step,self.again,rigid.STEPS],device=dev)
        self.upload()
        one()
        wp.synchronize_device(dev)
        self.check(1)
        reserve = 1984
        meter.check(2048+reserve)
        self.scratch = plate_batch.IntervalScratch(wp.empty(reserve*2**20,dtype=wp.uint8,device=dev))
        wp.synchronize_device(dev)
        meter.check(2048)
        with wp.ScopedAllocator(dev,self.scratch), wp.ScopedCapture() as cap:
            self.again.fill_(1)
            wp.capture_while(self.again,while_body=one)
        self.graph = cap.graph
        meter.check(2048)

    def upload(self):
        d,x = self.d,self.x
        mw.reset_data(self.model,d)
        self.step.zero_()
        self.high.zero_()
        self.hits.fill_(self.frames*rigid.STEPS)
        for k in ("qpos","qvel","qacc_warmstart"):
            getattr(d,k).assign(np.repeat(x[k][None,:],control.COUNT,axis=0).astype(np.float32))
        d.time.fill_(float(x["time"]))
        for data,field in ((self.recorded,"ctrl"),(self.loads,"loads"),(self.force,"force")):
            data.assign(x[field].astype(np.float32))
        self.expected = np.float32(x["time"])

    def check(self,nstep):
        high = self.high.numpy()
        require(self.step.numpy()[0] == nstep and not high[0] and not high[3]
                and 0 < high[1] <= 144 and high[2] > 0,
                f"Stopped after physics step {nstep} with status {high.tolist()}")
        for _ in range(1 if nstep == 1 else rigid.STEPS):
            self.expected += np.float32(control.STEP)
        require(np.all(self.d.time.numpy() == self.expected),"Inconsistent per-world clock")

    def simulate(self):
        self.meter.check(2048)
        self.upload()
        wp.capture_launch(self.graph)
        wp.synchronize_device(self.dev)
        self.check(rigid.STEPS)
        self.meter.check(2048)
        start = time.time()
        tic = time.perf_counter()
        cpu = time.process_time()
        self.upload()
        events = []
        for i in range(self.frames):
            self.meter.check(2048)
            wp.record_event(self.events[0])
            wp.capture_launch(self.graph)
            wp.record_event(self.events[1])
            wp.synchronize_device(self.dev)
            self.check((i+1)*rigid.STEPS)
            events.append(.001*wp.get_event_elapsed_time(*self.events))
        data = {k:getattr(self,k).numpy() for k in ("out","pos","vel","hits","high")}
        clock = dict(start=start,stop=time.time(),seconds=time.perf_counter()-tic,
                     cpu_s=time.process_time()-cpu,event_s=sum(events),
                     peak_constraints=int(data["high"][1]),peak_contacts=int(data["high"][2]),
                     scratch_bytes=self.scratch.used,end_clock=float(self.expected))
        require(min(events) > 0. and all(np.isfinite(v).all() for v in data.values()))
        return data,clock

def run(task,folder):
    require(mj.__version__ == "4.1.0" and task in control.ROOTS)
    meter = Meter(2048)
    t0 = time.perf_counter()
    m,x,meta,digest = control.fixture(task)
    host,info,receipt = control.control(task,"host")
    require(info["native"] == digest and max(info["constraint_peak"],meta["constraint_peak"]) <= 144
            and not meta["robot_contact"] and not info["robot_contact"])
    engine = Disturbance(m,x,meter)
    built = time.perf_counter()-t0
    data,clock = engine.simulate()
    article = data["out"]
    timepoints = control.timing(article[:,:,:7].astype(np.float64),
                               np.linalg.norm(article[:,:,7:10].astype(np.float64),axis=2),
                               x,meta["force_tick"])
    checks,looks = {},{}
    feat = rigid.features(m,data["pos"],data["vel"])
    require(np.array_equal(feat[:,:3],article[:,0,:3]) and np.array_equal(feat[:,19:25],article[:,0,7:]))
    for name,record in (("native",x),("host",host)):
        checks[name] = plate_batch.limits(record["features"],feat)
        checks[name]["end"] = plate_batch.limits(record["features"][-1:],feat[-1:])
        y = record["features"]
        looks[name] = control.timing(y[:,None,:7],np.linalg.norm(y[:,19:22],axis=1)[:,None],
                                     x,meta["force_tick"])["measured"]
    checks["versions"] = info["versions"]
    checks["versions"]["end"] = plate_batch.limits(x["features"][-1:],host["features"][-1:])
    hits = np.flatnonzero(data["hits"] < meta["steps"]).tolist()
    statuses = [looks["native"],looks["host"],timepoints["measured"]]
    same = all(len({r[k] for r in statuses}) == 1 for k in ("first","midpoint","end"))
    dest = folder/"response.npz"
    with dest.open("xb") as f:
        np.savez(f,**data,features=feat,forces=x["force"])
    steps = control.COUNT*meta["steps"]
    return dict(batch=control.OUT.name,task=task,worlds=control.COUNT,controls=[digest,receipt],
                measured_ticks=len(feat),steps=steps,setup_s=built,clock=clock,
                start=clock["start"],stop=clock["stop"],sha256=sha(dest.read_bytes()),
                moved=timepoints,control_looks=looks,same_shift_labels=same,checks=checks,
                agreement=same and not hits and all(not c["failures"] for c in checks.values()),
                robot_contact=hits,additional_task_rows=0)
