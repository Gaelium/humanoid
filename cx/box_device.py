"""cxbox01. Exact CPU evidence with streamed conservative face-axis screening on CUDA."""
import json
import sys
import time
from unittest.mock import patch

import numpy as np

from . import co_run
from .box_data import extract,stress,screened
from .box_native import BAND,PAD
from .co_run import ROOT,JOBS,require,sha
from .co_report import read
from .feed import save

ORDER = ((1,False),(1,True),(8,True),(64,True),(64,True),(8,True),(1,True),(1,False))


def reference():
    p = ROOT/"cx/results/cxbox01_control.json"
    prior = json.loads(read(p))
    require(prior["batch"]=="cxbox01" and prior["eligible"] and "planes" in prior["results"])
    folder = JOBS/"cxtwin01"/prior["folder"]
    data,arrays = extract(folder)
    require(prior["results"]==data and prior["hashes"]["result.json"]==sha(read(folder/"result.json")))
    return arrays,sha(read(p))


def geometry(wp,d,device):
    return [wp.array(d[k],dtype=t,device=device) for k,t in
            (("size",wp.vec3d),("radius",wp.float64),("first",wp.int32),("second",wp.int32))]


def control(wp,d):
    from .box_warp import classify
    p = wp.array(d["pose"],dtype=wp.vec3d,device="cpu")
    m = wp.zeros(d["near"].shape,dtype=wp.int32,device="cpu")
    args = [p,*geometry(wp,d,"cpu"),BAND+PAD,m]
    def compute():
        wp.launch(classify,dim=m.shape,inputs=args,device="cpu")
    compute()
    begin = time.process_time()
    for _ in range(10):
        compute()
    return m.numpy().copy(),1.e5*(time.process_time()-begin)/m.shape[0]


def plan(wp,d,batch,queued):
    """No unverified synchronous shortcut. All transfers and output reads count."""
    from .box_warp import classify
    source = d["pose"]
    f,b = d["near"].shape
    require(f%batch==0)
    positions = source[:,:,0].copy()
    orientations = source[:,:,1:].swapaxes(-1,-2).copy()
    size = geometry(wp,d,"cuda:0")
    buffers = []
    for start in range(0,f,batch):
        host = wp.empty((batch,source.shape[1],4),dtype=wp.vec3d,device="cpu",pinned=True)
        q = wp.empty(host.shape,dtype=wp.vec3d,device="cuda:0")
        m = wp.empty((batch,b),dtype=wp.int32,device="cuda:0")
        destination = wp.empty(m.shape,dtype=wp.int32,device="cpu",pinned=True)
        buffers.append((slice(start,start+batch),host,q,m,destination,host.numpy(),destination.numpy()))
    def run():
        for section,host,q,m,destination,view,_ in buffers:
            view[:,:,0] = positions[section]
            view[:,:,1:] = orientations[section].swapaxes(-1,-2)
            wp.copy(q,host)
            wp.launch(classify,dim=m.shape,inputs=[q,*size,BAND+PAD,m],device="cuda:0")
            wp.copy(destination,m)
            if not queued:
                wp.synchronize_device("cuda:0")
        if queued:
            wp.synchronize_device("cuda:0")
        return np.concatenate([v[-1] for v in buffers])
    return run


def measure(guard,fn,target,batch,queued):
    require(np.array_equal(fn(),target))
    count = 0
    start,cpu,begin = time.monotonic(),time.process_time(),time.time()
    while time.monotonic()-start<12. or count<4:
        guard.check()
        require(np.array_equal(fn(),target),"Changed queued mask")
        count += 1
    end,wall,cost = time.time(),time.monotonic()-start,time.process_time()-cpu
    n = count*len(target)
    return dict(batch=batch,queued=queued,passes=count,states=n,states_s=n/wall,
                wall_s=wall,cpu_s=cost,begin=begin,end=end)


def run(folder):
    co_run.inherited(folder)
    from .cuda_wait import configure
    policy = configure("block")
    import warp as wp
    from robot.weave import device
    wp.config.quiet = True
    d,control_sha = reference()
    synthetic = stress()
    samples = []
    with device(dict(device="cuda:0"),1300) as guard:
        expected,_ = control(wp,synthetic)
        observed = plan(wp,synthetic,len(expected),True)()
        stress_result = screened(synthetic,observed)
        require(stress_result["omitted"]==0 and np.array_equal(expected,observed) and
                np.array_equal(observed.reshape(4,7),np.tile([1,1,1,1,1,0,0],(4,1))))
        cpu,dispatch = control(wp,d)
        outcome = screened(d,cpu)
        require(outcome["omitted"]==0)
        methods = {spec:plan(wp,d,*spec) for spec in dict.fromkeys(ORDER)}
        for batch,queued in ORDER:
            record = measure(guard,methods[batch,queued],cpu,batch,queued)
            samples.append(record)
            print("Box",batch,"queued",queued,"states/s",round(record["states_s"],2),flush=True)
        actual = methods[64,True]()
        require(np.array_equal(actual,cpu))
        guard.check()
    p = folder/"mask.npy"
    with p.open("xb") as f:
        np.save(f,actual,allow_pickle=False)
    save(folder/"result.json",dict(task="boxes",batch="cxbox01",additional_task_rows=0,policy=policy,
         sources={k:sha(read(ROOT/"cx"/k)) for k in ("BOX.md","box_warp.py","box_native.py","box_data.py","box_device.sh")},
         mask_sha256=sha(read(p)),control_sha256=control_sha,stress=stress_result,screen=outcome,
         records=samples,cpu_screen_us=dispatch))


if __name__=="__main__":
    if len(sys.argv)==1:
        reference()
        with patch.dict(co_run.TASKS,boxes=("cx.box_device",800.,1.)):
            co_run.launch("boxes")
    else:
        name, = sys.argv[1:]
        require(name.startswith("boxes-") and "/" not in name)
        run(JOBS/"cxdual01"/name)
