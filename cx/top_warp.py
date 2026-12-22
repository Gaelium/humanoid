"""Run the original twenty-step graph with the mug's bounded surface contact."""
import os
from statistics import median
import time
from unittest.mock import patch

from .co_run import require
require(os.environ.get("CX_GPU_GUARDED")=="1" and os.environ.get("CUDA_VISIBLE_DEVICES")=="0")

import mujoco_warp as mw
import numpy as np
import warp as wp
from . import delay_warp, rigid, top_contact as top
from .co_report import read
from .reference import sha


@wp.kernel
def record(step: wp.array(dtype=int), q: wp.array2d(dtype=float), adr: int,
           trace: wp.array3d(dtype=float), high: wp.array(dtype=int)):
    i = wp.tid()
    s = step[0]
    if s < 0 or s >= trace.shape[0]:
        wp.atomic_max(high,0,1)
        return
    for k in range(3):
        trace[s,i,k] = q[i,adr+k]


class Flat(delay_warp.Lag):
    """Record every contact evaluation's geometry without changing the step itself."""
    def __init__(self,b,x,now,late,table):
        self.table = table
        step = mw.step
        def observed(model,d):
            require(model is self.model and d is self.d)
            step(model,d)
            wp.launch(record,self.n,inputs=[self.step,d.qpos,table["address"],self.trace,self.high],
                      device=self.dev)
        # The parent constructs one warm step and one graph body in this scope.
        with patch.object(mw,"step",observed):
            super().__init__(b,x,now,late)

    def upload(self):
        super().upload()
        if not hasattr(self,"trace"):
            self.trace = wp.empty((rigid.STEPS,self.n,3),dtype=float,device=self.dev)
        self.trace.fill_(float("inf"))

    def solve(self):
        t,cpu = time.perf_counter(),time.process_time()
        sample,c = super().solve()
        trace = self.trace.numpy()
        top.interior(self.table,trace)
        sample["trace"] = trace
        c["hashes"]["trace"] = sha(trace.tobytes())
        c["elapsed_s"] = time.perf_counter()-t
        c["cpu_s"] = time.process_time()-cpu
        c["stop"] = time.time()
        return sample,c


def run(folder):
    setup = time.perf_counter()
    b,x,now,late,old,meta = top.inputs()
    top.approved(meta,old,now,late)
    solve = Flat(b,x,now,late,meta["table"])
    seed,warm = solve.solve()
    del seed
    setup_s = time.perf_counter()-setup
    clocks = []
    start = time.time()
    for _ in range(rigid.REPS):
        last,c = solve.solve()
        clocks.append(c)
    stop = time.time()
    exact = all(c["hashes"]==warm["hashes"] for c in clocks)
    comparison,digests = top.evaluate(b,x,now,late,old,meta,last)
    path = folder/"predictions.npz"
    with path.open("xb") as out:
        np.savez(out,**last)
    return dict(batch=top.OUT.name,setup_s=setup_s,input=meta,start=start,stop=stop,
                steps=len(x["qpos"])*rigid.STEPS*rigid.REPS,clocks=clocks,warm=warm,
                scratch_bytes=solve.scratch.used,reserved_bytes=solve.scratch.storage.capacity,
                bitwise_repeat=exact,comparison=comparison,cpu_refs=digests,
                median_s=median(c["elapsed_s"] for c in clocks),sha256=sha(read(path)),
                additional_task_rows=0,adopted=False)
