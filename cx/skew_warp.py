"""Batched continuous clearance over independent coordinate delays."""
import json
import time
import numpy as np
import warp as wp

from . import arc_bound, arc_warp, box_data, panel_sweep, panel_warp, skew, watch_routes
from .co_report import read
from .co_run import require
from .reference import ROOT,sha

PREVIOUS = "8c416fd9f541e8d879aa90e937cd5310c0d9c34b64b871bc080487327f199a3f"


@wp.kernel
def guarded(q: wp.array2d(dtype=wp.float64),gaps: wp.array2d(dtype=wp.float64),
            a: wp.array(dtype=int),b: wp.array(dtype=int),chord: wp.array2d(dtype=wp.float64),
            coeff: wp.array2d(dtype=wp.float64),hinges: wp.array(dtype=wp.float64),
            epsilon: wp.float64,out: wp.array2d(dtype=wp.float64),minima: wp.array(dtype=wp.float64)):
    i,j = wp.tid()
    angle = wp.float64(0.)
    travel = wp.float64(0.)
    for k in range(q.shape[1]):
        delta = wp.abs(q[i+1,k]-q[i,k])
        angle += delta*hinges[k]
        travel += delta*coeff[j,k]
    gap = wp.min(gaps[i,j],gaps[i+1,j])
    penalty = wp.float64(.5)*travel
    if gap > wp.float64(0.):
        loss = wp.float64(.5)*(chord[i,a[j]]+chord[i,b[j]]) + wp.float64(.25)*angle*travel
        penalty = wp.min(penalty,loss+epsilon)
    result = gap-penalty
    out[i,j] = result
    wp.atomic_min(minima,0,result)


@wp.kernel
def deviations(q: wp.array2d(dtype=wp.float64),k: int,out: wp.array2d(dtype=wp.float64)):
    i,j = wp.tid()
    loss = wp.float64(0.)
    last = q.shape[0]-1
    for s in range(2):
        ref = q[wp.clamp(i+s-k//2,0,last),j]
        for lag in range(k+1):
            v = q[wp.clamp(i+s-lag,0,last),j]
            loss = wp.max(loss,wp.abs(v-ref))
    out[i,j] = loss


@wp.kernel
def delayed(nominal: wp.array2d(dtype=wp.float64),delta: wp.array2d(dtype=wp.float64),
            coeff: wp.array2d(dtype=wp.float64),k: int,slot: int,
            table: wp.array2d(dtype=wp.float64),minima: wp.array(dtype=wp.float64)):
    i,j = wp.tid()
    loss = wp.float64(0.)
    for t in range(coeff.shape[1]):
        loss += delta[i,t]*coeff[j,t]
    gap = nominal[wp.clamp(i-k//2,0,nominal.shape[0]-1),j]-loss
    table[i,j] = gap
    wp.atomic_min(minima,slot,gap)


class Robust(arc_warp.Path):
    def __init__(self,d,coeff,weights,dev):
        n,w = d["q"].shape
        self.tables = [[wp.empty((n-1+k,len(c)),dtype=wp.float64,device=dev)
                        for k in (0,*skew.K)] for c in coeff]
        self.delta = [wp.empty((n-1+k,w),dtype=wp.float64,device=dev) for k in skew.K]
        self.minima = wp.empty(4,dtype=wp.float64,device=dev)
        super().__init__(d,coeff,weights,dev)

    def compute(self):
        super().compute()
        self.minima.fill_(watch_routes.BAND)
        for k,z in zip(skew.K,self.delta,strict=True):
            wp.launch(deviations,z.shape,inputs=[self.q,k,z],device=self.dev)
        _,_,a,b = self.geometry
        for j,(x,y,dist) in enumerate(((a,b,self.gaps),(self.panel,self.capsule,self.limbs))):
            root = self.tables[j][0]
            wp.launch(guarded,root.shape,inputs=[self.q,dist,x,y,self.chord,self.coeff[j],self.hinges,
                      skew.EPS,root,self.minima],device=self.dev)
            for t,k in enumerate(skew.K,1):
                out = self.tables[j][t]
                wp.launch(delayed,out.shape,inputs=[root,self.delta[t-1],self.coeff[j],k,t,out,
                          self.minima],device=self.dev)

    def predict(self,q):
        begin,tic = time.time(),time.perf_counter()
        self.q.assign(q)
        wp.record_event(self.events[0])
        wp.capture_launch(self.graph)
        wp.record_event(self.events[1])
        wp.synchronize_device(self.dev)
        values = self.minima.numpy().copy()
        seconds = time.perf_counter()-tic
        return values,dict(start=begin,stop=time.time(),seconds=seconds,
                            event_s=wp.get_event_elapsed_time(*self.events)*.001)


def assess(old,coarse,prior,meter):
    name = prior["name"]
    path = watch_routes.OUT/(name+".npz")
    require(name == old["name"] == coarse["name"] and path.parent == watch_routes.OUT
            and sha(read(path)) == old["sha256"])
    with np.load(path,allow_pickle=False) as z:
        d = dict(z)
    box_data.validate({k:d[k] for k in ("pose","first","second","near","size","radius")})
    watch_routes.validate(d)
    coeff = panel_sweep.levers(d)
    weights = arc_bound.hinges(d["joints"],d["q"])
    meter.check(2048)
    engine = Robust(d,coeff,weights,meter.dev)
    clocks,hashes = [],[]
    for _ in range(2):
        meter.check(2048)
        minima,call = engine.predict(d["q"])
        clocks.append(call)
        old_device = [z.numpy() for z in engine.bounds]
        c_gpu = engine.chord.numpy()
        same = engine.check(d,np.stack((engine.nearest.numpy(),engine.closest_arm.numpy())))
        require(same == old["check"] and old["repeat"] and prior["repeat"]
                and sha(c_gpu.tobytes()+b"".join(v.tobytes() for v in old_device)) == prior["digest"])
        tables = [[z.numpy() for z in col] for col in engine.tables]
        require(all(np.all(col[0] <= old_bound) for col,old_bound in zip(tables,old_device,strict=True)))
        require(all(np.isfinite(z).all() for col in tables for z in col)
                and all(min(col[j].min() for col in tables)==v for j,v in enumerate(minima)))
        hashes.append(sha(b"".join(v.tobytes() for col in tables for v in col)))
    tic = time.perf_counter()
    arms,ref = panel_sweep.reference(d)
    c,previous,cpu = skew.reference(d,arms,coeff,weights)
    elapsed = time.perf_counter()-tic
    old_tables = [panel_warp.compare(r,t) for r,t in zip(previous,old_device,strict=True)]
    require(ref == coarse["reference"] and old_tables == prior["intervals"]
            and float(np.max(np.abs(c-c_gpu))) == prior["chord_error_m"]
            and old["agreement"] == prior["native_agreement"])
    traces = []
    inputs = [(d["first"],d["second"],d["reference"],engine.gaps.numpy()),
              (d["panel"],d["capsule"],arms,engine.limbs.numpy())]
    for j,(a,b,ends,observed) in enumerate(inputs):
        traces += skew.witnesses(previous[j],old_device[j],observed,ends,coeff[j],d["q"],c,c_gpu,a,b)
    checks = [[panel_warp.compare(u,v) for u,v in zip(p,q,strict=True)]
              for p,q in zip(cpu,tables,strict=True)]
    repeat = len(set(hashes))==1
    ok = bool(repeat and coarse["agreement"] and panel_warp.compare(arms,inputs[1][3])["ok"]
              and same["table"]["passed"] and prior["chord_error_m"] <= skew.EPS
              and all(row["ok"] for col in checks for row in col))
    limits = []
    for t,k in enumerate((0,*skew.K)):
        hit = skew.first_minimum(d,[col[t] for col in cpu])
        limit = min(hit["mm"],float(1000*minima[t]))-1000.*skew.EPS
        valid = ok and old["agreement"]
        limits.append(dict(delay_ms=5*k,device_mm=float(minima[t]*1000),control=hit,
            clearance_mm=limit,clear_2_5=valid and limit>2.5,clear_8=valid and limit>8.))
    return dict(name=name,agreement=ok,native=old["agreement"],previous=prior["agreement"],
        previous_boundary=traces,repeat=repeat,digest=hashes[0],limits=limits,calls=clocks,
        pairs=sum(z.size for col in tables for z in col),checks=checks,reference_s=elapsed)


def run(folder):
    from robot.telemetry import Meter
    meter = Meter(2048)
    src = read(arc_warp.BASE/panel_warp.ORIGINAL/"result.json")
    coarse = read(ROOT/"cx/results/cxroute04.json")
    prior = read(ROOT/"cx/results/cxroute05.json")
    require(sha(src)==panel_warp.DIGEST and sha(coarse)==arc_warp.PRIOR and sha(prior)==PREVIOUS)
    old = json.loads(src)["work"]
    baseline,original = [json.loads(r)["work"] for r in (coarse,prior)]
    require(old["source"]==sha(read(watch_routes.OUT/"input.json")) and len(old["programs"])==10
            and baseline["control"]==sha(src) and original["control"]==sha(coarse))
    rows = [assess(u,v,w,meter) for u,v,w in zip(
            old["programs"],baseline["results"],original["results"],strict=True)]
    calls = [c for r in rows for c in r["calls"]]
    count = sum(r["pairs"] for r in rows)
    return dict(batch="cxroute06",control=PREVIOUS,results=rows,agreement=all(r["agreement"] for r in rows),
                start=calls[0]["start"],stop=calls[-1]["stop"],steps=2*count,unique=count,
                unit="shape pair interval and lag bounds",gpu_work_s=sum(t["seconds"] for t in calls),
                additional_task_rows=0)
