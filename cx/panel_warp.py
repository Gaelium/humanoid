"""The original camera sweeps with conservative interpolation across each pair of commands."""
import json
import time

import numpy as np

from . import box_data, panel_sweep, trajectory_boxes, watch_routes, watch_warp
from .co_report import read
from .co_run import require
from .reference import sha
from .thermal_epoch import BASE

import warp as wp

ORIGINAL = "warp-11e5e31f31544b77b93005e9b37f7355"
DIGEST = "e8a78b13fcdd37bc2ac69465ee5cc998afa96ced59c9d5325c7d2a5ba29fd509"


@wp.kernel
def bound(q: wp.array2d(dtype=wp.float64),gap: wp.array2d(dtype=wp.float64),
          coeff: wp.array2d(dtype=wp.float64),out: wp.array2d(dtype=wp.float64),
          worst: wp.array(dtype=wp.float64)):
    i,j = wp.tid()
    travel = wp.float64(0.)
    for k in range(q.shape[1]):
        travel += wp.abs(q[i+1,k]-q[i,k])*coeff[j,k]
    v = wp.min(gap[i,j],gap[i+1,j])-wp.float64(.5)*travel
    out[i,j] = v
    wp.atomic_min(worst,0,v)


class CheckPath(watch_warp.Sweep):
    def __init__(self,d,coef,dev):
        self.coeff = [wp.array(a,dtype=wp.float64,device=dev) for a in coef]
        self.bounds = [wp.empty((len(d["q"])-1,len(a)),dtype=wp.float64,device=dev) for a in coef]
        self.worst = wp.empty(1,dtype=wp.float64,device=dev)
        super().__init__(d,dev)

    def compute(self):
        super().compute()
        self.worst.fill_(watch_routes.BAND)
        for gaps,c,b in zip((self.gaps,self.limbs),self.coeff,self.bounds,strict=True):
            wp.launch(bound,b.shape,inputs=[self.q,gaps,c,b,self.worst],device=self.dev)

    def check_live(self,d):
        start = time.time()
        tic = time.perf_counter()
        self.q.assign(d["q"])
        wp.record_event(self.events[0])
        wp.capture_launch(self.graph)
        wp.record_event(self.events[1])
        wp.synchronize_device(self.dev)
        value = float(self.worst.numpy()[0])
        elapsed = time.perf_counter()-tic
        return value,dict(start=start,stop=time.time(),seconds=elapsed,
                          event_s=wp.get_event_elapsed_time(*self.events)*.001)


def compare(a,b):
    status = trajectory_boxes.compare(a,b)
    changed = int(np.count_nonzero((a < watch_routes.NEAR) != (b < watch_routes.NEAR)))
    return dict(error=status["max_abs_m"],changed_near=changed,
                changed=status["changed"],ok=status["passed"] and not changed)


def assess(old,dev):
    key = old["name"]
    path = watch_routes.OUT/(key+".npz")
    require(path.parent == watch_routes.OUT and sha(read(path)) == old["sha256"])
    with np.load(path,allow_pickle=False) as z:
        d = dict(z)
    box_data.validate({k:d[k] for k in ("pose","first","second","near","size","radius")})
    watch_routes.validate(d)
    ref,evidence = panel_sweep.reference(d)
    coef = panel_sweep.levers(d)
    limits = [panel_sweep.intervals(d["q"],table,c)
              for table,c in zip((d["reference"],ref),coef,strict=True)]
    ctrl = min(float(v.min()) for v in limits)
    sweep = CheckPath(d,coef,dev)
    value,timing = sweep.check_live(d)
    nearest = np.stack((sweep.nearest.numpy(),sweep.closest_arm.numpy()))
    verify = sweep.check(d,nearest)
    require(verify == old["check"] and old["repeat"],"Previous contact result changed")
    measured = [compare(a,b.numpy()) for a,b in zip(limits,sweep.bounds,strict=True)]
    arms = compare(ref,sweep.limbs.numpy())
    agreed = (verify["table"]["passed"] and arms["ok"] and all(r["ok"] for r in measured)
              and abs(ctrl-value) <= trajectory_boxes.EPS)
    return dict(name=key,reference=evidence,capsules=arms,intervals=measured,
                agreement=agreed,native_agreement=old["agreement"],minimum_mm=value*1000.,
                clear_2_5=agreed and old["agreement"] and min(ctrl,value) > watch_routes.NEAR,
                clear_8=agreed and old["agreement"] and min(ctrl,value) > .008,
                steps=sum(a.size for a in limits),timing=timing)


def run(folder):
    from robot.telemetry import Meter
    meter = Meter(2048)
    raw = read(BASE/ORIGINAL/"result.json")
    end = json.loads(read(BASE/ORIGINAL/"end.json"))
    require(sha(raw) == DIGEST == end["files"]["result.json"] and end["status"] == 0)
    data = json.loads(raw)["work"]
    require(data["source"] == sha(read(watch_routes.OUT/"input.json")) and len(data["programs"]) == 10)
    results = []
    for old in data["programs"]:
        meter.check(2048)
        results.append(assess(old,meter.dev))
    return dict(batch="cxroute04",control=DIGEST,results=results,agreement=all(r["agreement"] for r in results),
                native_agreement=all(r["native_agreement"] for r in results),
                start=results[0]["timing"]["start"],stop=results[-1]["timing"]["stop"],
                steps=sum(r["steps"] for r in results),unit="shape pair interval bounds",
                gpu_work_s=sum(r["timing"]["seconds"] for r in results),additional_task_rows=0)
