"""Batched ordered path planning on both arms. Every branch must complete all three stages."""
import json
import os
import time
from statistics import median

from .co_run import require
require(os.environ.get("CX_GPU_GUARDED") == "1" and os.environ.get("CUDA_VISIBLE_DEVICES") == "0")
import numpy as np
import warp as wp

from . import frozen, ik_bench, ik_warp, mug_routes, route_control
from .co_report import read
from .reference import sha


@wp.kernel
def line_gate(q: wp.array3d(dtype=wp.float64), segment: wp.array(dtype=int), weight: wp.array(dtype=wp.float64),
              pi: wp.float64, jumps: wp.array2d(dtype=wp.float64)):
    a,j = wp.tid()
    k = segment[j]
    if j == 0:
        return
    if k != segment[j-1]:
        return
    worst = wp.float64(0.)
    for h in range(6):
        step = q[a,j,h]-q[a,j-1,h]
        if h == 3:
            step = ik_warp.wrap(step,pi)
        worst = wp.max(worst,wp.abs(step)*weight[h])
    wp.atomic_max(jumps,a,k,worst)


@wp.kernel
def path_gate(legs: wp.array(dtype=int), minimum: wp.array2d(dtype=wp.float64),
              jump: wp.array2d(dtype=wp.float64), bound: wp.float64,
              valid: wp.array2d(dtype=int), paths: wp.array2d(dtype=int)):
    a,j = wp.tid()
    feasible = int(1)
    for k in range(legs[j],legs[j+1]):
        ok = int(minimum[a,k] >= wp.float64(0.) and jump[a,k] <= bound)
        valid[a,k] = ok
        feasible = wp.min(feasible,ok)
    paths[a,j] = feasible


@wp.kernel
def ordered(groups: wp.array(dtype=int), paths: wp.array2d(dtype=int), picked: wp.array2d(dtype=int)):
    a,j = wp.tid()
    choice = int(-1)
    for k in range(groups[j],groups[j+1]):
        if choice < 0 and paths[a,k] == 1:
            choice = k
    picked[a,j] = choice


class Planner(ik_warp.Screen):
    def __init__(self,arrays):
        super().__init__(arrays)
        dev = self.dev
        self.weight = wp.empty(6,dtype=wp.float64,device=dev)
        self.legs = wp.empty(len(arrays["segments"]),dtype=int,device=dev)
        self.group = wp.empty(len(arrays["groups"]),dtype=int,device=dev)
        self.jump = wp.empty((4,self.k),dtype=wp.float64,device=dev)
        self.valid = wp.empty((4,self.k),dtype=int,device=dev)
        self.paths = wp.empty((4,len(arrays["segments"])-1),dtype=int,device=dev)
        self.picked = wp.empty((4,len(arrays["groups"])-1),dtype=int,device=dev)
        self.populate(arrays)
        self.compute()
        wp.synchronize_device(dev)
        with wp.ScopedCapture() as cap:
            self.compute()
        self.graph = cap.graph

    def populate(self,arrays):
        self.stations.assign(arrays["stations"])
        self.arms.assign(arrays["geometry"])
        self.segment.assign(np.repeat(np.arange(self.k,dtype=np.int32),arrays["counts"]))
        self.weight.assign(arrays["weight"])
        self.legs.assign(arrays["segments"])
        self.group.assign(arrays["groups"])
        self.minimum.fill_(np.inf)
        self.jump.zero_()

    def compute(self):
        wp.launch(ik_warp.evaluate,(4,self.n),inputs=[self.stations,self.arms,self.segment,np.pi,
                  1,self.joints,self.margins,self.minimum],device=self.dev)
        wp.launch(line_gate,(4,self.n),inputs=[self.joints,self.segment,self.weight,
                  np.pi,self.jump],device=self.dev)
        wp.launch(path_gate,self.paths.shape,inputs=[self.legs,self.minimum,self.jump,
                  4.*mug_routes.STEP+.02,self.valid,self.paths],device=self.dev)
        wp.launch(ordered,self.picked.shape,inputs=[self.group,self.paths,self.picked],device=self.dev)

    def select(self,arrays):
        self.populate(arrays)
        wp.record_event(self.start)
        wp.capture_launch(self.graph)
        wp.record_event(self.stop)
        wp.synchronize_device(self.dev)
        return self.picked.numpy(),wp.get_event_elapsed_time(self.start,self.stop)*.001

    def validate(self,ref,ctrl):
        from hashlib import sha256
        full = dict(joints=self.joints.numpy(),margin=self.margins.numpy(),minimum=self.minimum.numpy())
        result = ik_bench.compare(ref,full)
        jumps,validity,path = self.jump.numpy(),self.valid.numpy(),self.paths.numpy()
        err = float(np.max(np.abs(jumps-ctrl["jump"])))
        valid = np.array_equal(validity,ctrl["valid"])
        paths = np.array_equal(path,ctrl["paths"])
        digest = sha256()
        for arr in (*full.values(),jumps,validity,path):
            digest.update(memoryview(arr).cast("B"))
        return dict(inverse=result,jump_error=err,same_legs=valid,same_paths=paths,dense_sha256=digest.hexdigest(),
                    passed=result["passed"] and err <= ik_bench.TOL and valid and paths)


def run(folder):
    from robot.telemetry import Meter
    setup = time.perf_counter()
    meter = Meter(2048)
    base = mug_routes.OUT
    meta = json.loads(read(base/"input.json"))
    require(meta["batch"] == "cxroute01" and meta["source"] == "join0i" and
            frozen.activate() == meta["fable"] and sha(read(base/"choices.npz")) == meta["sha256"])
    from fable import kin
    with np.load(base/"choices.npz",allow_pickle=False) as f:
        arrays = dict(f)
    route_control.validate(arrays)
    planner = Planner(arrays)
    planner.select(arrays)
    def cpu():
        ref,_ = ik_bench.vector(kin,arrays)
        return ref,route_control.reduce(arrays,ref)
    reference,ctrl = cpu()
    warm = time.perf_counter()-setup
    rows = []
    controls = []
    for i in range(8):
        for gpu in ((True,False) if i%2 == 0 else (False,True)):
            meter.check()
            begins = time.time()
            tic,c = time.perf_counter(),time.process_time()
            if gpu:
                paths,event = planner.select(arrays)
            else:
                ref,baseline = cpu()
                paths,event = baseline["picked"],None
            decision = route_control.outcomes(paths)
            elapsed,cost = time.perf_counter()-tic,time.process_time()-c
            stop = time.time()
            record = dict(start=begins,stop=stop,seconds=elapsed,cpu_s=cost,event_s=event,
                          decision=decision,picks_sha256=sha(paths.tobytes()))
            if gpu:
                record.update(validation=planner.validate(reference,ctrl))
                rows.append(record)
            else:
                require(all(np.array_equal(ref[k],reference[k]) for k in ref)
                        and all(np.array_equal(baseline[k],ctrl[k]) for k in ctrl))
                controls.append(record)
    speed = median(r["seconds"] for r in controls)/median(r["seconds"] for r in rows)
    repeat = len({r["validation"]["dense_sha256"] for r in rows}) == 1
    passed = repeat and all(r["validation"]["passed"] and r["picks_sha256"] == sha(ctrl["picked"].tobytes())
                            for r in rows)
    count = int(len(arrays["stations"])*4)
    return dict(batch="cxroute01",input=meta,unit="arm and branch IK evaluations",unique=count,
                steps=count*len(rows),start=rows[0]["start"],stop=rows[-1]["stop"],setup_s=warm,
                gpu=rows,control=controls,agreement=passed,repeat=repeat,speed=speed,
                gpu_work_s=sum(r["seconds"] for r in rows),additional_task_rows=0,
                eligible_for_shadow=passed and speed >= 1.5)
