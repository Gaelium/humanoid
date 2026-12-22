"""MuJoCo Warp rollout with on-device contact history and a transition veto."""
import os
import time
from copy import copy

from .co_run import require
require(os.environ.get("CX_GPU_GUARDED") == "1" and os.environ.get("CUDA_VISIBLE_DEVICES") == "0")

import mujoco as mj
import mujoco_warp as mw
import numpy as np
import warp as wp

from robot.telemetry import Meter
from . import plate_contact, rigid, rigid_warp
from .reference import sha


@wp.kernel
def sample(step: wp.array(dtype=int), vel: wp.array2d(dtype=float), offset: int,
           ncon: wp.array(dtype=int), ids: wp.array(dtype=int), pair: wp.array(dtype=wp.vec2i),
           body: wp.array(dtype=int), article: int, fixed: wp.array(dtype=int), com: wp.array2d(dtype=wp.vec3),
           depth: wp.array(dtype=float), point: wp.array(dtype=wp.vec3),
           frame: wp.array(dtype=wp.mat33), dim: wp.array(dtype=int),
           address: wp.array2d(dtype=int), force: wp.array2d(dtype=float), adhesion: wp.array(dtype=float),
           counts: wp.array3d(dtype=int), details: wp.array4d(dtype=float),
           speeds: wp.array3d(dtype=float), error: wp.array(dtype=int)):
    j = wp.tid()
    k = step[0]
    if k >= speeds.shape[0]:
        wp.atomic_max(error, 0, 1)
        return
    if j < speeds.shape[1]:
        for axis in range(6):
            speeds[k,j,axis] = vel[j,offset+axis]
    if j >= ncon[0]:
        return
    w = ids[j]
    a = pair[j][0]
    b = pair[j][1]
    if a < 0 or b < 0 or a >= body.shape[0] or b >= body.shape[0] or w < 0 or w >= vel.shape[0]:
        wp.atomic_max(error,0,1)
        return
    if body[a] != article and body[b] != article:
        return
    other = a
    if body[a] == article:
        other = b
    i = wp.atomic_add(counts,k,w,0,1)
    if i >= details.shape[2] or dim[j] > 6 or dim[j] <= 0 or dim[j] > address.shape[1]:
        wp.atomic_max(error,0,1)
        return
    if address[j,0] >= 0:
        wp.atomic_add(counts,k,w,1+fixed[other],1)
    details[k,w,i,0] = float(a)
    details[k,w,i,1] = float(b)
    details[k,w,i,2] = depth[j]
    details[k,w,i,3] = float(dim[j])
    details[k,w,i,22] = wp.where(body[a] == article,-1.0,1.0)
    for h in range(3):
        details[k,w,i,4+h] = point[j][h]
        details[k,w,i,7+h] = frame[j][0,h]
        details[k,w,i,16+h] = frame[j][1,h]
        details[k,w,i,19+h] = frame[j][2,h]
        details[k,w,i,23+h] = com[w,article][h]
    # The frozen plant has elliptic cones. Its scalar rows are the local wrench components.
    if address[j,0] >= 0:
        details[k,w,i,26] = 1.0
        for h in range(dim[j]):
            adr = address[j,h]
            if adr < 0 or adr >= force.shape[1]:
                wp.atomic_max(error,0,1)
            else:
                details[k,w,i,10+h] = force[w,adr]
        details[k,w,i,10] -= adhesion[j]


@wp.kernel
def advance(step: wp.array(dtype=int), again: wp.array(dtype=int), end: int):
    step[0] += 1
    again[0] = int(step[0] < end)


@wp.kernel
def transition(counts: wp.array3d(dtype=int), veto: wp.array(dtype=int), extended: int):
    # Flag mixed support or a change in active hand / support counts at any point.
    w = wp.tid()
    bad = int(0)
    supported = int(0)
    for k in range(counts.shape[0]):
        moving = counts[k,w,1]
        fixed = counts[k,w,2]
        if extended != 0 and fixed > 0:
            supported = 2
        if (moving > 0 and fixed > 0) or moving != counts[0,w,1] or fixed != counts[0,w,2]:
            bad = 1
    veto[w] = bad+supported


class Forecast:
    """One graph step reused for all worlds. Only the compact veto crosses during timed predictions."""
    def __init__(self, m, streams, *, deterministic=False, dense=False):
        self.meter = Meter(2048)
        dev = self.dev = self.meter.dev
        n = self.n = len(streams["qpos"])
        self.streams = streams
        require(m.opt.cone == mj.mjtCone.mjCONE_ELLIPTIC and m.opt.timestep == .00025 and not m.na)
        if dense:
            require(deterministic and m.opt.jacobian == mj.mjtJacobian.mjJAC_AUTO and
                    32 < m.nv <= 60 and not mj.mj_isSparse(m))
            # Keep the native reference and the original XML unchanged.
            m = copy(m)
            m.opt.jacobian = mj.mjtJacobian.mjJAC_DENSE
            require(not mj.mj_isSparse(m))
        self.model = model = mw.put_model(m)
        if dense:
            require(not model.is_sparse)
        self.extended = int(deterministic)
        model.opt.deterministic = int(mw.DeterminismType.ALL if deterministic else
                                      mw.DeterminismType.CONTACTS | mw.DeterminismType.CONSTRAINT)
        # ALL uses deterministic reduction scratch proportional to nworld * njmax.
        # 512 rows × 411 worlds exceeded Warp's signed 32-bit scratch shape limit.
        # Reserve twice the observed peak and reject even a near-full row table.
        self.row_capacity = 160 if deterministic else 512
        self.d = d = mw.put_data(m, mj.MjData(m), nworld=n, nconmax=192, njmax=self.row_capacity)
        require(all(getattr(d,k).device == dev for k in streams))
        self.high = wp.zeros(4,dtype=int,device=dev)
        self.step = wp.zeros(1,dtype=int,device=dev)
        self.again = wp.zeros(1,dtype=int,device=dev)
        self.counts = wp.zeros((rigid.STEPS,n,3),dtype=int,device=dev)
        self.details = wp.zeros((rigid.STEPS,n,32,27),dtype=float,device=dev)
        self.speeds = wp.zeros((rigid.STEPS,n,6),dtype=float,device=dev)
        self.veto = wp.zeros(n,dtype=int,device=dev)
        self.body = wp.array(m.geom_bodyid,dtype=int,device=dev)
        self.fixed = wp.array((m.body_weldid[m.geom_bodyid] == 0).astype(np.int32),dtype=int,device=dev)
        self.events = [wp.Event(enable_timing=True) for _ in range(2)]
        c = d.contact
        def one():
            mw.step(model,d)
            wp.launch(rigid_warp.audit,(n,max(m.nq,m.nv)),inputs=[
                d.qpos,d.qvel,d.nefc,d.nacon,d.overflow,self.high],device=dev)
            wp.launch(sample,max(n,c.geom.shape[0]),inputs=[
                self.step,d.qvel,int(m.joint("object").dofadr[0]),d.nacon,c.worldid,c.geom,
                self.body,m.body("article").id,self.fixed,d.xipos,c.dist,c.pos,c.frame,c.dim,
                c.efc_address,d.efc.force,c.adhesion,self.counts,self.details,self.speeds,self.high],device=dev)
            wp.launch(advance,1,inputs=[self.step,self.again,rigid.STEPS],device=dev)
        self.upload()
        one()
        wp.launch(transition,n,inputs=[self.counts,self.veto,self.extended],device=dev)
        wp.synchronize_device(dev)
        self.meter.check()
        with wp.ScopedCapture() as cap:
            one()
        self.graphs = {1:cap.graph}
        self.substep = one

    def capture_interval(self):
        """Record one bounded loop, keeping the solver and every per-step audit."""
        from .plate_batch import IntervalScratch
        require(rigid.STEPS not in self.graphs)
        reserve = 1536
        self.meter.check(2048+reserve)
        storage = wp.empty(reserve*2**20,dtype=wp.uint8,device=self.dev)
        self.scratch = IntervalScratch(storage)
        wp.synchronize_device(self.dev)
        self.meter.check(2048)
        with wp.ScopedAllocator(self.dev,self.scratch), wp.ScopedCapture() as cap:
            self.again.fill_(1)
            wp.capture_while(self.again,while_body=self.substep)
        self.graphs[rigid.STEPS] = cap.graph
        self.meter.check(2048)

    def upload(self):
        mw.reset_data(self.model,self.d)
        for a in (self.high,self.step,self.counts,self.details):
            a.zero_()
        for key, x in self.streams.items():
            getattr(self.d,key).assign(x.astype(np.float32))

    def solve(self, group=1):
        self.meter.check()
        require(group in self.graphs and rigid.STEPS % group == 0)
        begins = time.time()
        cpu, start = time.process_time(),time.perf_counter()
        self.upload()
        wp.record_event(self.events[0])
        for _ in range(rigid.STEPS//group):
            wp.capture_launch(self.graphs[group])
        wp.launch(transition,self.n,inputs=[self.counts,self.veto,self.extended],device=self.dev)
        wp.record_event(self.events[1])
        wp.synchronize_device(self.dev)
        q,v,clock,flags,high,steps = [a.numpy() for a in (self.d.qpos,self.d.qvel,self.d.time,
                                                      self.veto,self.high,self.step)]
        elapsed, cost = time.perf_counter()-start, time.process_time()-cpu
        ends = time.time()
        event = wp.get_event_elapsed_time(*self.events)*.001
        require(not high[0] and not high[3] and high[2] > 0 and steps[0] == rigid.STEPS and event > 0
                and high[1] <= .9*self.row_capacity
                and np.isfinite(q).all() and np.isfinite(v).all() and np.allclose(clock,.005,atol=1.e-8,rtol=0),
                "Failed forecast or insufficient contact storage")
        return q,v,dict(start=begins,stop=ends,group=group,jacobian="sparse" if self.model.is_sparse else "dense",
                        elapsed_s=elapsed,cpu_s=cost,event_s=event,peak_contacts=int(high[2]),
                        peak_constraints=int(high[1]),row_capacity=self.row_capacity,
                        flagged=np.flatnonzero(flags & 1).tolist(),
                        supported=np.flatnonzero(flags & 2).tolist())


def run(folder):
    start = time.perf_counter()
    require(mj.__version__ == "4.1.0")
    m,x = plate_contact.inputs()
    old = {k:plate_contact.original(k)[0]["features"][0] for k in ("native","host","warp")}
    solve = Forecast(m,x)
    solve.solve()
    setup = time.perf_counter()-start
    begins = time.time()
    t = time.perf_counter()
    rows = [solve.solve() for _ in range(rigid.REPS)]
    measured = time.perf_counter()-t
    ends = time.time()
    q,v,clocks = zip(*rows,strict=True)
    features = [rigid.features(m,a,b) for a,b in zip(q,v,strict=True)]
    checks = {key:[rigid.compare(base,y) for y in features] for key,base in old.items()}
    checks["repeat"] = [rigid.compare(features[0],y) for y in features[1:]]
    screen = plate_contact.screen(checks,clocks)
    velocity = solve.speeds.numpy()
    contact = solve.details.numpy()
    require(np.isfinite(contact).all() and np.isfinite(velocity).all() and
            np.array_equal(velocity[-1],features[-1][:,19:25]), "Incomplete contact or velocity history")
    counts = solve.counts.numpy()
    path = folder/"contact.npz"
    with path.open("xb") as f:
        np.savez(f,features=features,q=q,v=v,counts=counts,contacts=contact,velocity=velocity)
    release = plate_contact.compare_release(counts,contact,velocity)
    steps = rigid.N*rigid.STEPS*rigid.REPS
    return dict(batch="cxrigid02",checks=checks,clocks=clocks,warmup_s=setup,start=begins,stop=ends,
                steps=steps,unique_worlds=rigid.N,elapsed_s=measured,steps_per_s=steps/measured,
                median_batch_s=float(np.median([c["elapsed_s"] for c in clocks])),
                arrays_sha256=sha(path.read_bytes()),screen=screen,release=release,additional_task_rows=0)
