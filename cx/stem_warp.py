"""Determine directed stem sectors on the GPU and recheck every bin independently."""
from math import atan2,pi
import os
import time
from unittest.mock import patch

from .co_run import require
require(os.environ.get("CX_GPU_GUARDED")=="1" and os.environ.get("CUDA_VISIBLE_DEVICES")=="0")

import numpy as np
import warp as wp

from cxsense import mug
from . import mug_return as study, place, place_warp
from .reference import sha


@wp.kernel
def bins(points:wp.array(dtype=wp.vec3d),center:wp.vec3d,bounds:wp.vec4d,step:wp.float64,
         which:wp.array(dtype=wp.int32),hist:wp.array(dtype=wp.int32)):
    i = wp.tid()
    x = points[i]-center
    rad = wp.sqrt(x[0]*x[0]+x[1]*x[1])
    which[i] = -1
    if rad>bounds[0] and rad<bounds[1] and x[2]>bounds[2] and x[2]<bounds[3]:
        k = (int(wp.rint(wp.atan2(x[1],x[0])/step))+72)%72
        which[i] = k
        wp.atomic_add(hist,k,1)


@wp.kernel
def sectors(hist:wp.array(dtype=wp.int32),votes:wp.array(dtype=wp.int32)):
    i = wp.tid()
    total = int(0)
    for s in range(5):
        total += hist[(i+s+70)%72]
    votes[i] = total


@wp.kernel
def selected(which:wp.array(dtype=wp.int32),sector:wp.int32,keep:wp.array(dtype=wp.int32)):
    i = wp.tid()
    gap = wp.abs(which[i]-sector)
    keep[i] = 0
    if which[i]>=0 and (gap<=2 or gap>=70):
        keep[i] = 1


def choose(points,room,dev,reference):
    """Signed angles retain the original order and libm mean after device selection."""
    require(points.ndim==2 and points.shape[1]==3 and 0<len(points)<=512*384
            and points.dtype==np.float64 and np.isfinite(points).all())
    center = [room["x"]+room["drive"],room["y"],room["z"]]
    r,h = room["dims"][0]/2.,room["dims"][2]
    bounds = [r+.025,r+.058,.15*h,.85*h]
    x,y,z = (points-center).T
    rho = np.hypot(x,y)
    take = (rho>bounds[0])&(rho<bounds[1])&(z>bounds[2])&(z<bounds[3])
    phi = np.arctan2(y[take],x[take])
    expect = np.full(len(points),-1,dtype=np.int32)
    expect[take] = np.rint(phi/(pi/36.)).astype(np.int32)%72
    count = np.bincount(expect[take],minlength=72)
    sectors_ref = sum(np.roll(count,k) for k in range(-2,3))
    baseline = reference(points,room)
    begin = time.perf_counter()
    packed = wp.array(np.ascontiguousarray(points),dtype=wp.vec3d,device=dev)
    which,hist,votes,keep = [wp.empty(n,dtype=wp.int32,device=dev) for n in (len(points),72,72,len(points))]
    def run():
        hist.zero_()
        wp.launch(bins,len(points),inputs=[packed,wp.vec3d(*center),wp.vec4d(*bounds),pi/36.,which,hist],device=dev)
        wp.launch(sectors,72,inputs=[hist,votes],device=dev)
        wp.synchronize_device(dev)
        totals = votes.numpy()
        best = int(np.argmax(totals))
        wp.launch(selected,len(points),inputs=[which,best,keep],device=dev)
        wp.synchronize_device(dev)
        return (which.numpy(),hist.numpy(),totals,keep.numpy())
    first = run()
    cold = time.perf_counter()-begin
    begin = time.perf_counter()
    repeat = run()
    second = time.perf_counter()-begin
    require(all(np.array_equal(a,b) for a,b in zip(first,repeat,strict=True)))
    ids,histogram,weights,mask = first
    require(np.array_equal(ids,expect) and np.array_equal(histogram,count)
            and np.array_equal(weights,sectors_ref) and np.isin(mask,[0,1]).all())
    best = int(np.argmax(weights))
    distance = lambda a: np.abs((a-best+36)%72-36)
    rival = int(weights[distance(np.arange(72))>=7].max())
    accepted = mask.astype(bool)
    require(np.array_equal(accepted,take&(distance(expect)<=2)) and
            accepted.sum()==weights[best]>=max(12,3*rival) and np.ptp(z[accepted])>=.020)
    angles = phi[accepted[take]]
    answer = atan2(np.sin(angles).sum(),np.cos(angles).sum()),int(weights[best])
    require(answer==baseline,"Directed heading changed")
    return answer,dict(exact=True,repeat=True,points=len(points),retained=int(take.sum()),sector=best,
                       votes=answer[1],rival=rival,z_span_m=float(np.ptp(z[accepted])),
                       mask=sha(mask.tobytes()),bin_ids=sha(ids.tobytes()),angle=answer[0],
                       first_s=cold,repeat_s=second)


def run(cell,folder):
    require(cell in study.CELLS)
    original = mug.stem_angle
    observations = []
    def observe(points,room):
        require(not observations)
        result,log = choose(points,room,"cuda:0",original)
        observations.append(log)
        return result
    with patch.multiple(place,OUT=study.OUT/cell,BATCH=study.BATCH),patch.object(mug,"stem_angle",observe):
        work = place_warp.run(folder)
    log, = observations
    require(log["angle"]==work["estimate"]["yaw"])
    work.update(cell=cell,stem=log,gpu_work_s=work["gpu_work_s"]+log["first_s"])
    return work
