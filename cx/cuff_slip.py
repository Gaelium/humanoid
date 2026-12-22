"""Read the original tracked material at Lift and Hold without stepping the plant."""
import json
import os
from pathlib import Path
import sys

import numpy as np

from . import cool
from .co_report import read
from .co_run import require
from .reference import ROOT,sha

LIFT = 47200
HOLD = 51920
STOP = HOLD+1400
CELLS = ("short1","long1")


def deformation(offset,delta):
    """Keep the official unaligned displacement. The rigid fit is descriptive only."""
    require(offset.shape == delta.shape and offset.ndim == 2 and offset.shape[1] == 3
            and len(offset) >= 3 and np.isfinite([offset,delta]).all())
    def p90(y):
        return float(np.percentile(np.linalg.norm(y,axis=1),90))
    x = offset-offset.mean(axis=0)
    y = offset+delta
    y = y-y.mean(axis=0)
    u,_,vt = np.linalg.svd(x.T@y)
    u[:,-1] *= np.sign(np.linalg.det(u@vt))
    rot = u@vt
    return dict(p90_mm=p90(delta),translation_mm=delta.mean(axis=0).tolist(),
                centered_mm=p90(y-x),shape_mm=p90(y-x@rot),
                rotation_deg=float(np.rad2deg(np.arccos(np.clip(.5*(np.trace(rot)-1.),-1.,1.)))))


def inspect(cell):
    from cxcloth import transfer_table as table
    from cxcloth.coupled_log import boundary,read_block
    from cxcloth.transport import frame
    from robot.shell_resume import unpack
    require(cell in CELLS)
    folder = ROOT/".local/cxcloth/cxcloth15"/cell
    raw = read(folder/"full.json")
    record = json.loads(raw)
    scored = table.panel("full")["rows"][cell]
    require(sha(raw) == scored["full"]["sha256"] and scored["carry_of_6120"] >= 0)
    peak = scored["metrics"]["slip_mm"]
    start = LIFT+1
    link = scored["grip"]["sha256"]
    prefix = read(folder/"grip.json")
    require(sha(prefix) == link)
    grip = json.loads(prefix)
    number = grip["progress"]["blocks"]
    prior = folder/f"block-{number-1:04d}.npz"
    require(prior.resolve() == prior)
    snap,link = unpack(prior)
    require(link == grip["progress"]["chain_sha256"] and json.loads(str(snap["meta"]))["end"] == start)
    n = record["metrics"]["vertices"][-1]
    axes = frame(record["cell"]["layers"][-1]["yaw"])
    def patch(meta,arrays):
        task = meta["task"]
        ids,offset = task["patches"]["0"]
        part = arrays["w_x"][-n:][ids]
        trace = task["trace"][-1]
        require(abs(trace[0]-(meta["end"]-1)/4000.) < 1.e-8 and abs(trace[-1]-task["slip"]) < 1.e-10)
        delta = part-np.asarray(trace[2:5])-offset
        stats = deformation(1000.*np.asarray(offset)@axes,1000.*delta@axes)
        require(stats["p90_mm"] <= task["slip"]*1000.+1.e-8)
        return dict(phase=trace[1],time_s=trace[0],load_N=trace[-3],rise_mm=1000.*trace[5],
                    peak_mm=1000.*task["slip"],**stats)
    initial = json.loads(str(snap["meta"]))
    patch0 = initial["task"]["patches"]
    readings = [patch(initial,snap)]
    path = []
    until = record["progress"]["end"]
    while start < until:
        end = boundary(start)
        name = record["tail"] if end == until else f"block-{number:04d}.npz"
        meta,arrays,link = read_block(folder/name,link,start,end)
        tick = end-1
        if tick <= STOP+200:
            task = meta["task"]
            require(task["patches"] == patch0)
            path.append((tick,1000.*task["slip"]))
            if tick%800 == 0 and tick < STOP:
                readings.append(patch(meta,arrays))
        number += 1
        start = end
    require(link == record["progress"]["chain_sha256"] and number == record["progress"]["blocks"]
            and abs(path[-1][1]-peak)<1.e-8 and np.all(np.diff(np.array(path)[:,1])>=0))
    def when(threshold):
        j = next((i for i,(_,y) in enumerate(path) if y >= threshold),None)
        if j is not None:
            return [(path[j][0]-200)/4000.,path[j][0]/4000.]
    return dict(cell=cell,report=sha(raw),vertices=len(patch0["0"][0]),slip_mm=peak,
                events=scored["failures"],slip_12mm_window_s=when(12.),peak_window_s=when(peak-1.e-8),
                samples=readings,paired_carry=scored["carry_of_6120"],paired_hold=scored["hold_of_1400"])


if __name__ == "__main__":
    require(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15
            and os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.prefix) == ROOT/".local/gpu")
    if len(sys.argv) == 1:
        cool.MODULES += ("cx.cuff_slip",)
        sys.argv[1:] = ["--light","cx.cuff_slip","read"]
        cool.main()
    else:
        require(sys.argv[1:] == ["read"])
        print(json.dumps([inspect(cell) for cell in CELLS],allow_nan=False,indent=2))
