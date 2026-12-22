"""Bounded CUDA graphs for the two measured push approximations."""
import os
import time

from .co_run import require
require(os.environ.get("CX_GPU_GUARDED") == "1" and os.environ.get("CUDA_VISIBLE_DEVICES") == "0")

import mujoco as mj
import mujoco_warp as mw
import numpy as np
import warp as wp

from robot.telemetry import Meter
from . import contact_transfer as fit, plate_batch, rigid_warp
from .co_report import read
from .reference import sha


@wp.kernel
def drive(step: wp.array(dtype=int), path: wp.array3d(dtype=float), velocity: wp.array2d(dtype=float),
          q: wp.array2d(dtype=float), v: wp.array2d(dtype=float)):
    j = wp.tid()
    i = step[0]
    if i % 20 == 0:
        r = i // 20
        q[j,7] = path[r,j,0]
        q[j,8] = path[r,j,1]
        v[j,6] = velocity[j,0]
        v[j,7] = velocity[j,1]


@wp.kernel
def sample(step: wp.array(dtype=int), q: wp.array2d(dtype=float), v: wp.array2d(dtype=float),
           data: wp.array3d(dtype=float)):
    j = wp.tid()
    i = step[0]
    if i % 20 == 19:
        r = i // 20
        for k in range(9):
            data[r,j,k] = q[j,k]
        for k in range(8):
            data[r,j,9+k] = v[j,k]


@wp.kernel
def chunk(step: wp.array(dtype=int), again: wp.array(dtype=int), width: int):
    step[0] += 1
    again[0] = int(step[0] % width != 0)


class Stroke:
    """Separate contact sets. Keep all drive samples and states on device."""
    width = 400

    def __init__(self,kind):
        m = fit.model(kind)
        n = fit.N
        self.meter = Meter(2048)
        dev = self.dev = self.meter.dev
        require(fit.SUB == 20 and fit.STEPS % self.width == 0 and mj.__version__ == "4.1.0")
        model = self.model = mw.put_model(m)
        model.opt.deterministic = int(mw.DeterminismType.ALL)
        surface = np.repeat(m.geom_friction[None,:,:],n,axis=0)
        surface[:,0,0] = [x for x,_,_ in fit.WORLD]
        model.geom_friction = wp.array(surface.astype(np.float32),dtype=wp.vec3,device=dev)
        require(model.geom_friction.shape == (n,m.ngeom) and not model.is_sparse)
        d = self.d = mw.put_data(m,mj.MjData(m),nworld=n,nconmax=16,njmax=64)
        require(d.qpos.device == d.qvel.device == dev and d.qpos.shape == (n,9))
        self.path = wp.array(fit.PATH.astype(np.float32),device=dev)
        self.velocity = wp.array(fit.STROKE[:,2:].astype(np.float32),device=dev)
        self.data = wp.zeros((fit.INTERVALS,n,17),device=dev)
        self.step = wp.zeros(1,dtype=int,device=dev)
        self.again = wp.zeros(1,dtype=int,device=dev)
        self.high = wp.zeros(4,dtype=int,device=dev)
        self.events = [wp.Event(enable_timing=True) for _ in range(2)]
        def advance():
            wp.launch(drive,n,inputs=[self.step,self.path,self.velocity,d.qpos,d.qvel],device=dev)
            mw.step(model,d)
            wp.launch(rigid_warp.audit,(n,9),inputs=[d.qpos,d.qvel,d.nefc,d.nacon,d.overflow,self.high],
                      device=dev)
            wp.launch(sample,n,inputs=[self.step,d.qpos,d.qvel,self.data],device=dev)
            wp.launch(chunk,1,inputs=[self.step,self.again,self.width],device=dev)
        self.reset()
        advance()
        wp.synchronize_device(dev)
        require(self.step.numpy()[0] == 1 and not self.high.numpy()[0] and not self.high.numpy()[3])
        self.meter.check(2048+256)
        self.scratch = plate_batch.IntervalScratch(wp.empty(256*2**20,dtype=wp.uint8,device=dev))
        wp.synchronize_device(dev)
        with wp.ScopedAllocator(dev,self.scratch), wp.ScopedCapture() as cap:
            self.again.fill_(1)
            wp.capture_while(self.again,while_body=advance)
        self.graph = cap.graph
        self.meter.check(2048)

    def reset(self):
        mw.reset_data(self.model,self.d)
        for a in (self.high,self.step,self.data):
            a.zero_()

    def solve(self):
        self.meter.check(2048)
        started = time.time()
        t = time.perf_counter()
        cpu = time.process_time()
        self.reset()
        wp.record_event(self.events[0])
        for _ in range(fit.STEPS//self.width):
            wp.capture_launch(self.graph)
        wp.record_event(self.events[1])
        wp.synchronize_device(self.dev)
        x = self.data.numpy().copy()
        hi,elapsed = self.high.numpy(),self.d.time.numpy()
        count = int(self.step.numpy()[0])
        wall,cost = time.perf_counter()-t,time.process_time()-cpu
        stop = time.time()
        gpu = wp.get_event_elapsed_time(*self.events)*.001
        self.meter.check(2048)
        clock = np.cumsum(np.full(fit.STEPS,.00025,dtype=np.float32))[-1]
        require(0 < gpu <= wall and count == fit.STEPS and np.all(elapsed == clock)
                and not hi[0] and 0 < hi[1] <= 48 and 0 < hi[2] < fit.N*16 and not hi[3]
                and np.isfinite(x).all(),"Clock, slot or numerical guard failed")
        return x,dict(sha256=sha(x.tobytes()),steps=count,rows=int(hi[1]),contacts=int(hi[2]),
                      event_s=gpu,elapsed_s=wall,cpu_s=cost,start=started,stop=stop)


def run(folder):
    meta = fit.inputs()
    for key in ("native","host"):
        fit.control(key,meta)
    start = time.time()
    elapsed = time.perf_counter()
    actual,clocks,scratch = {},{},{}
    for kind in fit.KINDS:
        branch = Stroke(kind)
        scratch[kind] = branch.scratch.used
        actual[kind],first = branch.solve()
        repeat,second = branch.solve()
        require(np.array_equal(actual[kind],repeat) and first["sha256"] == second["sha256"],
                "A repeated physical stroke changed")
        clocks[kind] = [first,second]
        del repeat,branch
    stop = time.time()
    build_and_test = time.perf_counter()-elapsed
    fit.validate(actual)
    comparison = fit.compare(meta,actual)
    path = folder/"trajectory.npz"
    with path.open("xb") as out:
        np.savez(out,**actual)
    steps = len(fit.KINDS)*fit.N*fit.STEPS
    return dict(input=meta,batch=fit.OUT.name,bitwise_repeat=True,clocks=clocks,steps=steps,
                start=start,stop=stop,repeat_steps=steps,unit="distinct push steps",
                scratch_bytes=scratch,reserved_each=256*2**20,sha256=sha(read(path)),
                gpu_work_s=sum(x[0]["elapsed_s"] for x in clocks.values()),
                build_and_test_s=build_and_test,comparison=comparison,adopted=False)
