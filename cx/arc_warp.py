"""Batched joint interpolation clearance from camera-based recovery plans."""
import json
import time

import numpy as np

from . import arc_bound,box_data,panel_sweep,panel_warp,trajectory_boxes,watch_routes,watch_warp
from .co_report import read
from .co_run import require
from .reference import ROOT,sha
from .thermal_epoch import BASE
import warp as wp


PRIOR = "48d47fee53dde5d4157ad6097465b3a2610edbdbc63c73fa1ddbc15bdac864fc"


@wp.kernel
def movement(pose: wp.array3d(dtype=wp.vec3d),size: wp.array(dtype=wp.vec3d),
             caps: wp.array(dtype=int),chord: wp.array2d(dtype=wp.float64)):
    t,g = wp.tid()
    shift = pose[t+1,g,0]-pose[t,g,0]
    span = wp.float64(0.)
    if caps[g] == 1:
        lever = size[g][1]*(pose[t+1,g,3]-pose[t,g,3])
        span = wp.max(wp.length(shift+lever),wp.length(shift-lever))
    else:
        for i in range(8):
            d = wp.vec3d(shift[0],shift[1],shift[2])
            for k in range(3):
                r = size[g][k]*wp.float64(2*((i>>k)&1)-1)
                d += r*(pose[t+1,g,k+1]-pose[t,g,k+1])
            span = wp.max(span,wp.length(d))
    chord[t,g] = span


@wp.kernel
def swept(q: wp.array2d(dtype=wp.float64),gaps: wp.array2d(dtype=wp.float64),
          a: wp.array(dtype=int),b: wp.array(dtype=int),
          chord: wp.array2d(dtype=wp.float64),coeff: wp.array2d(dtype=wp.float64),
          hinges: wp.array(dtype=wp.float64),out: wp.array2d(dtype=wp.float64),
          worst: wp.array(dtype=wp.float64)):
    i,j = wp.tid()
    omega = wp.float64(0.)
    travel = wp.float64(0.)
    for k in range(q.shape[1]):
        delta = wp.abs(q[i+1,k]-q[i,k])
        omega += delta*hinges[k]
        travel += delta*coeff[j,k]
    distance = wp.min(gaps[i,j],gaps[i+1,j])
    subtract = wp.float64(.5)*travel
    if distance > wp.float64(0.):
        c = chord[i,a[j]]+chord[i,b[j]]
        subtract = wp.min(subtract,wp.float64(.5)*c+wp.float64(.25)*omega*travel)
    v = distance-subtract
    out[i,j] = v
    wp.atomic_min(worst,0,v)


class Path(panel_warp.CheckPath):
    def __init__(self,d,coeff,weights,dev):
        mask = np.zeros(len(d["size"]),np.int32)
        mask[d["capsule"]] = 1
        self.caps = wp.array(mask,dtype=int,device=dev)
        self.hinges = wp.array(weights,dtype=wp.float64,device=dev)
        self.chord = wp.empty((len(d["q"])-1,len(mask)),dtype=wp.float64,device=dev)
        super().__init__(d,coeff,dev)

    def compute(self):
        watch_warp.Sweep.compute(self)
        size,_,a,b = self.geometry
        wp.launch(movement,self.chord.shape,inputs=[self.shapes,size,self.caps,self.chord],device=self.dev)
        self.worst.fill_(watch_routes.BAND)
        for i,(x,y,dist) in enumerate(((a,b,self.gaps),(self.panel,self.capsule,self.limbs))):
            wp.launch(swept,self.bounds[i].shape,inputs=[self.q,dist,x,y,self.chord,self.coeff[i],
                      self.hinges,self.bounds[i],self.worst],device=self.dev)


def assess(old,coarse,meter):
    name = old["name"]
    p = watch_routes.OUT/(name+".npz")
    require(name == coarse["name"] and p.parent == watch_routes.OUT and sha(read(p)) == old["sha256"])
    with np.load(p,allow_pickle=False) as z:
        d = dict(z)
    box_data.validate({k:d[k] for k in ("pose","first","second","near","size","radius")})
    watch_routes.validate(d)
    coeff = panel_sweep.levers(d)
    weights = arc_bound.hinges(d["joints"],d["q"])
    meter.check(2048)
    engine = Path(d,coeff,weights,meter.dev)
    clocks,digests = [],[]
    for i in range(2):
        meter.check(2048)
        value,t = engine.check_live(d)
        clocks.append(t)
        nearest = np.stack((engine.nearest.numpy(),engine.closest_arm.numpy()))
        same = engine.check(d,nearest)
        require(same == old["check"] and old["repeat"],"Changed original distance or pose")
        chords = engine.chord.numpy()
        bounds = [b.numpy() for b in engine.bounds]
        require(np.isfinite(chords).all() and all(np.isfinite(a).all() for a in bounds)
                and value == min(a.min() for a in bounds))
        digests.append(sha(chords.tobytes()+b"".join(b.tobytes() for b in bounds)))
    tic = time.perf_counter()
    limbs,source = panel_sweep.reference(d)
    require(source == coarse["reference"] and old["agreement"] == coarse["native_agreement"])
    ctrl,checks = arc_bound.reference(d,limbs,coeff,weights)
    elapsed = time.perf_counter()-tic
    previous = min(float(a.min()) for a,b in checks)
    minimum = min(float(b.min()) for a,b in checks)
    eps = trajectory_boxes.EPS
    require(abs(previous-.001*coarse["minimum_mm"]) <= eps)
    tables = [panel_warp.compare(b,out) for (_,b),out in zip(checks,bounds,strict=True)]
    error = float(np.max(np.abs(ctrl-chords)))
    repeat = len(set(digests)) == 1
    agree = (repeat and coarse["agreement"] and same["table"]["passed"] and
             panel_warp.compare(limbs,engine.limbs.numpy())["ok"] and error <= eps and
             all(row["ok"] for row in tables) and abs(minimum-value) <= eps)
    ok = agree and old["agreement"]
    bound = min(minimum,value)-eps
    pairs = sum(b.size for b in bounds)
    return dict(name=name,native_agreement=old["agreement"],agreement=agree,repeat=repeat,
                chord_error_m=error,intervals=tables,digest=digests[0],calls=clocks,pairs=pairs,
                original_mm=coarse["minimum_mm"],endpoint_mm=old["closest_mm"],minimum_mm=1000.*value,
                cpu_bound_mm=1000.*minimum,control_s=elapsed,
                clear_2_5=ok and bound>watch_routes.NEAR,clear_8=ok and bound>.008)


def run(folder):
    from robot.telemetry import Meter
    meter = Meter(2048)
    src = read(BASE/panel_warp.ORIGINAL/"result.json")
    prev = read(ROOT/"cx/results/cxroute04.json")
    require(sha(src) == panel_warp.DIGEST and sha(prev) == PRIOR)
    old = json.loads(src)["work"]
    reference = json.loads(prev)["work"]
    require(old["source"] == sha(read(watch_routes.OUT/"input.json"))
            and len(old["programs"]) == len(reference["results"]) == 10 and reference["control"] == sha(src))
    rows = [assess(a,b,meter) for a,b in zip(old["programs"],reference["results"],strict=True)]
    calls = [c for r in rows for c in r["calls"]]
    unique = sum(r["pairs"] for r in rows)
    return dict(batch="cxroute05",control=PRIOR,results=rows,agreement=all(r["agreement"] for r in rows),
                native_agreement=all(r["native_agreement"] for r in rows),start=calls[0]["start"],
                stop=calls[-1]["stop"],steps=2*unique,unique=unique,unit="shape pair interval bounds",
                gpu_work_s=sum(r["seconds"] for r in calls),additional_task_rows=0)
