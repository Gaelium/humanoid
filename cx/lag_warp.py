"""Compute every original delayed pair on CUDA, preserving the tight memory limit."""
import gc
import os
import time

from .co_run import require
require(os.environ.get("CX_GPU_GUARDED") == "1" and os.environ.get("CUDA_VISIBLE_DEVICES") == "0")

import numpy as np

from . import delay_warp, lag_panel as study, rigid
from .co_report import read
from .reference import sha


def merge(head,seen,first,ix,last,n,total):
    """Write every endpoint once and reject any inconsistency at chunk boundaries."""
    k = len(last["decisions"])
    for key,val in last.items():
        if key == "decisions":
            require(val.shape == (k,3) and 0 <= first <= total-k)
            head.setdefault(key,np.empty((total,3),dtype=val.dtype))[first:first+k] = val
            continue
        series = key in ("counts","omega")
        axis = 1 if series else 0
        data = np.swapaxes(val,axis,0)
        require(len(data) == len(ix))
        if key not in head:
            shape = (n,*data.shape[1:])
            head[key] = np.swapaxes(np.empty(shape,dtype=data.dtype),axis,0)
        view = np.swapaxes(head[key],axis,0)
        known = seen[ix]
        require(np.array_equal(view[ix[known]],data[known]),"Inconsistent shared endpoint")
        view[ix] = data
    seen[ix] = True


def run(tag,folder):
    m,x,a,b,meta = scene = study.collect(tag)
    for native in ("native","host"):
        study.control(tag,native,meta)
    output,graphs = {},[]
    seen = np.zeros(meta["worlds"],bool)
    before = time.time()
    for first,ix,u,v in study.chunks(a,b):
        start = time.perf_counter()
        solver = delay_warp.Lag(m,{k:t[ix] for k,t in x.items()},u,v)
        seed,warm = solver.solve()
        setup = time.perf_counter()-start
        del seed
        times = []
        for _ in range(rigid.REPS):
            end,c = solver.solve()
            require(c["hashes"] == warm["hashes"],"Failed bitwise reproducibility")
            times.append(c)
        merge(output,seen,first,ix,end,len(seen),len(b))
        graphs.append(dict(first=first,pairs=len(v),worlds=len(ix),setup_s=setup,warm=warm,clocks=times,
                           scratch=solver.scratch.used,reserved=solver.scratch.storage.capacity))
        del solver,end
        gc.collect()
    require(seen.all() and sum(g["pairs"] for g in graphs) == len(b))
    stop = time.time()
    clocks = [t for g in graphs for t in g["clocks"]]
    comparison,digests = study.compare(tag,*scene,output)
    path = folder/"predictions.npz"
    with path.open("xb") as f:
        np.savez(f,**output)
    return dict(batch=study.OUT.name+tag,input=meta,start=clocks[0]["start"],stop=clocks[-1]["stop"],
                build_and_test_s=stop-before,gpu_work_s=sum(t["elapsed_s"] for t in clocks),
                graphs=graphs,steps=len(seen)*rigid.STEPS*rigid.REPS,
                submitted_steps=sum(g["worlds"] for g in graphs)*rigid.STEPS*rigid.REPS,
                comparison=comparison,cpu_refs=digests,sha256=sha(read(path)),adopted=False,
                additional_task_rows=0)
