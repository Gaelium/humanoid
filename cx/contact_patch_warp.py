"""Clip the 24 candidate edges per contacting pair and reduce all four hand spans."""
import time

import numpy as np
import warp as wp

from . import contact_patch as test,trajectory_warp
from .co_run import require
from .reference import sha


@wp.func
def clip(p: wp.vec3d,d: wp.vec3d,half: wp.vec3d):
    lo = wp.float64(0.)
    hi = wp.float64(1.)
    for axis in range(3):
        if d[axis]==wp.float64(0.):
            if wp.abs(p[axis])>half[axis]:
                hi = wp.float64(-1.)
        else:
            s = (-half[axis]-p[axis])/d[axis]
            t = (half[axis]-p[axis])/d[axis]
            lo = wp.max(lo,wp.min(s,t))
            hi = wp.min(hi,wp.max(s,t))
    return lo,hi


@wp.kernel
def overlap(a: wp.array(dtype=wp.vec3d),b: wp.array(dtype=wp.vec3d),t: wp.array(dtype=wp.vec3d),
            r: wp.array(dtype=wp.mat33d),part: wp.array(dtype=int),half: wp.array2d(dtype=wp.float64),
            edges: int,valid: wp.array(dtype=int),out: wp.array2d(dtype=wp.float64)):
    i = wp.tid()
    low = wp.float64(1.e10)
    high = wp.float64(-1.e10)
    inv = wp.transpose(r[i])
    # The two shapes share the same jaw-local z coordinate after transforming the endpoints.
    for k in range(edges):
        p,d = trajectory_warp.edge(a[i],k)
        lo,hi = clip(inv*(p-t[i]),inv*d,b[i])
        if lo<=hi:
            left = p[2]+lo*d[2]
            right = p[2]+hi*d[2]
            low = wp.min(low,wp.min(left,right))
            high = wp.max(high,wp.max(left,right))
        q,u = trajectory_warp.edge(b[i],k)
        start = t[i]+r[i]*q
        slope = r[i]*u
        f,g = clip(start,slope,a[i])
        if f<=g:
            x = start[2]+f*slope[2]
            y = start[2]+g*slope[2]
            low = wp.min(low,wp.min(x,y))
            high = wp.max(high,wp.max(x,y))
    valid[i] = 1
    if low>high:
        valid[i] = 0
        low = wp.float64(0.)
        high = wp.float64(0.)
    out[i,0] = low
    out[i,1] = high
    for j in range(4):
        h = half[j,part[i]]
        out[i,j+2] = wp.max(wp.float64(0.),wp.min(h,high)-wp.max(-h,low))


def run(folder):
    from robot.telemetry import Meter
    meter = Meter(2048)
    host,meta,digest = test.reference()
    meter.check(2048)
    dev,n = meter.dev,len(host["a"])
    setup = time.perf_counter()
    def load(x,dtype):
        return wp.array(np.ascontiguousarray(x),dtype=dtype,device=dev)
    params = [load(host[k],wp.vec3d) for k in ("a","b","t")]
    params += [load(host["r"],wp.mat33d),load(host["keys"][:,3],int),
               load(np.asarray(test.span.PROFILES,dtype=float)*.0005,wp.float64)]
    valid = wp.empty(n,dtype=int,device=dev)
    out = wp.empty((n,6),dtype=wp.float64,device=dev)
    events = [wp.Event(enable_timing=True) for _ in range(2)]
    wp.load_module(device=dev,module=overlap.module)
    wp.synchronize_device(dev)
    setup_s = time.perf_counter()-setup
    calls,hashes = [],[]
    for _ in range(2):
        meter.check(2048)
        begin,tic = time.time(),time.perf_counter()
        params[2].assign(host["t"])
        params[3].assign(host["r"])
        wp.record_event(events[0])
        wp.launch(overlap,n,inputs=[*params,12,valid,out],device=dev)
        wp.record_event(events[1])
        raw,flags = out.numpy().copy(),valid.numpy().copy()
        wall = time.perf_counter()-tic
        calls.append(dict(start=begin,stop=time.time(),seconds=wall,
                          event_s=wp.get_event_elapsed_time(*events)*.001))
        require(np.isfinite(raw).all() and np.isin(flags,[0,1]).all())
        hashes.append(sha(raw.tobytes()+flags.tobytes()))
    ref = np.column_stack((host["span"],host["width"]))
    cuts = (0.,.0002,.0008,.002,.0025,.008,.012)
    changed = {str(v):int(np.count_nonzero((ref<v)!=(raw<v))) for v in cuts}
    error = float(np.max(np.abs(ref-raw)))
    labels = int(np.count_nonzero((ref[:,2:]>test.EPS)!=(raw[:,2:]>test.EPS)))
    exact = bool(flags.all() and host["valid"].all() and np.array_equal(flags,host["valid"])
                 and len(set(hashes))==1 and error<=test.EPS and not any(changed.values()) and labels==0)
    reports = test.summary(raw[:,2:],host)
    require(test.binding()==meta["source"])
    decisions = {}
    for j,(report,control) in enumerate(zip(reports,meta["summaries"],strict=True)):
        name = report["profile"]
        changes = [r["profiles"][name] for r in meta["rows"]]
        decisions[name] = bool(exact and not report["missing"] and not report["extra"]
                               and not control["missing"] and not control["extra"]
                               and not meta["additional_box_keys"][j] and
                               all(x["lost"]==0 and x["positive"]==0 for x in changes))
    return dict(batch=test.OUT.name,reference=digest,unique=n,edges_per_pair=24,profiles=4,
                steps=2*n,unit="active box intersections",gpu_work_s=sum(c["seconds"] for c in calls),
                start=calls[0]["start"],stop=calls[-1]["stop"],setup_s=setup_s,calls=calls,
                agreement=exact,error_m=error,changed=changed,presence_changes=labels,
                valid=int(flags.sum()),digest=hashes[0],repeat=len(set(hashes))==1,results=reports,
                geometric_eligibility=decisions,additional_task_rows=0)
