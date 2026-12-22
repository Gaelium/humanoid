"""Double precision projection and timing limits in the device trajectory graph."""
import json
import time

import numpy as np
import warp as wp

from . import arc_bound,box_data,panel_sweep,panel_timing as timer,panel_warp,skew,skew_warp,watch_routes
from .co_report import read
from .co_run import require
from .reference import ROOT,sha
from .thermal_epoch import BASE

PRIOR = "3448106c722eabcf4d950762514094eab1f032fc05d9ec471f9974a7a73b0085"


@wp.kernel
def envelopes(q: wp.array2d(dtype=wp.float64),rates: wp.array3d(dtype=wp.float64)):
    i,j = wp.tid()
    m = wp.float64(0.)
    for r in range(3):
        lo = wp.max(i-r,0)
        hi = wp.min(i+r,q.shape[0]-2)
        m = wp.max(m,wp.abs(q[lo+1,j]-q[lo,j]))
        m = wp.max(m,wp.abs(q[hi+1,j]-q[hi,j]))
        rates[r,i,j] = m


@wp.kernel
def bound(poses: wp.array3d(dtype=wp.vec3d),size: wp.array(dtype=wp.vec3d),
          fixed: wp.array(dtype=int),moving: wp.array(dtype=int),capsule: int,
          rates: wp.array3d(dtype=wp.float64),hinges: wp.array(dtype=wp.float64),
          coeff: wp.array2d(dtype=wp.float64),nominal: wp.array2d(dtype=wp.float64),
          ms: wp.array(dtype=int),eps: wp.float64,
          table: wp.array3d(dtype=wp.float64),minima: wp.array(dtype=wp.float64)):
    i,j = wp.tid()
    p = fixed[j]
    g = moving[j]
    turn = wp.float64(0.)
    travel = wp.vec3d()
    for k in range(coeff.shape[1]):
        turn += rates[0,i,k]*hinges[k]
        for r in range(3):
            travel[r] += rates[r,i,k]*coeff[j,k]
    support = wp.float64(-1.e30)
    for axis in range(3):
        n = poses[0,p,axis+1]
        high = wp.float64(1.e30)
        low = wp.float64(1.e30)
        for h in range(2):
            center = wp.dot(n,poses[i+h,g,0]-poses[0,p,0])
            extent = size[p][axis]
            if capsule != 0:
                extent += size[g][0]+size[g][1]*wp.abs(wp.dot(n,poses[i+h,g,3]))
            else:
                for d in range(3):
                    extent += size[g][d]*wp.abs(wp.dot(n,poses[i+h,g,d+1]))
            high = wp.min(high,center-extent)
            low = wp.min(low,-center-extent)
        support = wp.max(support,wp.max(high,low))
    base = nominal[i,j]
    if base > wp.float64(0.):
        base = wp.max(base,support-wp.float64(.25)*turn*travel[0]-eps)
    for slot in range(ms.shape[0]):
        lag = ms[slot]
        value = base-wp.float64(lag)/wp.float64(10.)*travel[(lag+9)//10]
        table[slot,i,j] = value
        wp.atomic_min(minima,slot,value)


class Timed(skew_warp.Robust):
    def __init__(self,d,coeff,weights,dev):
        n,w = d["q"].shape
        self.rates = wp.empty((3,n-1,w),dtype=wp.float64,device=dev)
        self.offsets = wp.array(np.asarray(timer.MS,np.int32),dtype=int,device=dev)
        self.limits = wp.empty(len(timer.MS),dtype=wp.float64,device=dev)
        self.output = [wp.empty((len(timer.MS),n-1,len(c)),dtype=wp.float64,device=dev) for c in coeff]
        self.pair_ids = [[wp.array(r,dtype=int,device=dev) for r in pair] for pair in timer.pairs(d)]
        super().__init__(d,coeff,weights,dev)

    def compute(self):
        super().compute()
        self.limits.fill_(1.e30)
        wp.launch(envelopes,(self.q.shape[0]-1,self.q.shape[1]),inputs=[self.q,self.rates],device=self.dev)
        for j,ids in enumerate(self.pair_ids):
            root = self.tables[j][0]
            wp.launch(bound,root.shape,inputs=[self.shapes,self.geometry[0],*ids,j,self.rates,self.hinges,
                      self.coeff[j],root,self.offsets,skew.EPS,self.output[j],self.limits],device=self.dev)

    def evaluate(self,q):
        start,tic = time.time(),time.perf_counter()
        self.q.assign(q)
        wp.record_event(self.events[0])
        wp.capture_launch(self.graph)
        wp.record_event(self.events[1])
        wp.synchronize_device(self.dev)
        out = self.limits.numpy().copy()
        elapsed = time.perf_counter()-tic
        return out,dict(start=start,stop=time.time(),seconds=elapsed,
                        event_s=wp.get_event_elapsed_time(*self.events)*.001)


def assess(original,previous,meter):
    name = original["name"]
    p = watch_routes.OUT/(name+".npz")
    require(previous["name"]==name and p.parent==watch_routes.OUT and sha(read(p))==original["sha256"]
            and previous["repeat"] and previous["agreement"] and previous["native"]==original["agreement"])
    with np.load(p,allow_pickle=False) as z:
        d = dict(z)
    watch_routes.validate(d)
    box_data.validate({k:d[k] for k in ("pose","first","second","near","size","radius")})
    coef = panel_sweep.levers(d)
    hinges = arc_bound.hinges(d["joints"],d["q"])
    meter.check(2048)
    engine = Timed(d,coef,hinges,meter.dev)
    hashes,calls = [],[]
    for _ in range(2):
        meter.check(2048)
        minima,timing = engine.evaluate(d["q"])
        calls.append(timing)
        same = engine.check(d,np.stack((engine.nearest.numpy(),engine.closest_arm.numpy())))
        old = [[v.numpy() for v in col] for col in engine.tables]
        require(same==original["check"] and original["repeat"]
                and sha(b"".join(t.tobytes() for col in old for t in col))==previous["digest"])
        observed = [v.numpy() for v in engine.output]
        require(all(np.isfinite(a).all() and (a[:-1]>=a[1:]).all() for a in observed)
                and all(min(col[j].min() for col in observed)==m for j,m in enumerate(minima)))
        hashes.append(sha(b"".join(t.tobytes() for t in observed)))
    tic = time.perf_counter()
    arms,_ = panel_sweep.reference(d)
    _,_,controls = skew.reference(d,arms,coef,hinges)
    require(previous["checks"]==[[panel_warp.compare(a,b) for a,b in zip(x,y,strict=True)]
                                  for x,y in zip(controls,old,strict=True)])
    nominal = [c[0] for c in controls]
    improved = timer.reference(d,nominal,coef,hinges)
    elapsed = time.perf_counter()-tic
    tests = [[panel_warp.compare(a,b) for a,b in zip(x,y,strict=True)]
             for x,y in zip(improved,observed,strict=True)]
    repeat = len(set(hashes))==1
    ok = bool(repeat and all(c["ok"] for s in tests for c in s) and
              panel_warp.compare(arms,engine.limbs.numpy())["ok"] and same["table"]["passed"])
    limits = []
    for t,ms in enumerate(timer.MS):
        hit = skew.first_minimum(d,[col[t] for col in improved])
        mm = min(hit["mm"],float(1000.*minima[t]))-1000.*skew.EPS
        prior = previous["limits"][0]
        eligible = ok and previous["native"]
        limits.append(dict(delay_ms=ms,control=hit,device_mm=float(minima[t]*1000.),clearance_mm=mm,
            clear_2_5=eligible and prior["clear_2_5"] and mm>2.5,clear_8=eligible and prior["clear_8"] and mm>8.))
    return dict(name=name,agreement=ok,native=previous["native"],previous=previous["limits"][0]["clear_8"],
        repeat=repeat,digest=hashes[0],limits=limits,calls=calls,pairs=sum(t.size for t in observed),
        checks=tests,reference_s=elapsed,prior_limit=timer.witness(d,previous,nominal,improved))


def run(folder):
    from robot.telemetry import Meter
    meter = Meter(2048)
    raw = read(BASE/panel_warp.ORIGINAL/"result.json")
    src = read(ROOT/"cx/results/cxroute06.json")
    require(sha(raw)==panel_warp.DIGEST and sha(src)==PRIOR)
    orig,prev = [json.loads(r)["work"] for r in (raw,src)]
    require(orig["source"]==sha(read(watch_routes.OUT/"input.json")) and len(orig["programs"])==10
            and prev["control"]==skew_warp.PREVIOUS and prev["agreement"])
    results = [assess(o,p,meter) for o,p in zip(orig["programs"],prev["results"],strict=True)]
    calls = [c for r in results for c in r["calls"]]
    count = sum(r["pairs"] for r in results)
    return dict(batch="cxroute07",control=PRIOR,results=results,agreement=all(r["agreement"] for r in results),
                start=calls[0]["start"],stop=calls[-1]["stop"],steps=2*count,unique=count,
                unit="shape pair interval and timing budgets",gpu_work_s=sum(t["seconds"] for t in calls),
                additional_task_rows=0)
