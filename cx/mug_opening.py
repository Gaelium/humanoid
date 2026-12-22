"""Test a concrete recovery decision on the four saved mugs, with no dynamics.

Could the existing G9 jaw-opening signal warn of the measured loss? Use the
complete range over final closing and carry as an upper bound on departures
from *any* reference inside that sampled closing interval. A sampled excursion
alone cannot prove four consecutive 200 Hz ticks or authorize a retry.
"""
import json
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace

import mujoco as mj
import numpy as np

from robot.instruments import Sensors
from robot.pad_shape import aliases
from . import frozen, mug_hold, mug_return, replay, twin
from .co_report import read
from .co_run import require
from .reference import ROOT, sha

HOLD = "628ef0c57ac9958a24a477c23adba9b8b0d55e9691aabb9afbeae155bdfb2db6"


def envelope(closing, carry, band):
    """All values are integer tenths of a millimetre, including the band."""
    a,b = np.asarray(closing), np.asarray(carry)
    require(0 < band and all(x.ndim==1 and x.size and np.issubdtype(x.dtype,np.signedinteger)
                             and x.min()>=-100 and x.max()<=1300
                             for x in (a,b)))
    b = b.astype(np.int64)
    bound = np.maximum(abs(b-int(a.min())),abs(b-int(a.max())))
    return dict(closing_range_mm=[int(a.min())/10,int(a.max())/10],
                carry_range_mm=[int(b.min())/10,int(b.max())/10],
                upper_bound_mm=int(bound.max())/10,possible=np.flatnonzero(bound>band).tolist())


def sample(m,z,record,band):
    tag = record["notes"]["arm"]
    require(tag in ("a","b"))
    names = [tag+s for s in "lr"]
    ids = np.array([m.actuator(s).id for s in names])
    j = m.actuator_trnid[ids,0]
    require([m.joint(i).name for i in j]==names and np.all(m.jnt_type[j]==mj.mjtJoint.mjJNT_SLIDE))
    d = mj.MjData(m)
    sensor = SimpleNamespace(s=SimpleNamespace(v=d,m=m,gap_q=m.jnt_qposadr[j]),
                             pads={m.geom(s+"pad").id for s in names},pad_alias=aliases(m))
    ticks = mug_hold.carry(z["phase"])
    # At 20 Hz the last two Grip samples fit inside the final 120 ms.
    closing = [int(ticks[0])-2,int(ticks[0])-1]
    require(min(closing)>=0 and all(z["phase"][i]=="Grip" for i in closing))
    opening, missing, extras = [], [], []
    for i in [*closing,*ticks]:
        d.qpos[:] = z["qpos"][i]
        mj.mj_fwdPosition(m,d)
        require(not d.warning.number.any() and np.array_equal(z["qpos"][i],d.qpos))
        counts = np.rint(Sensors.gap(sensor)*10000).astype(np.int64)
        require(np.array_equal(counts,np.rint(z["qpos"][i,m.jnt_qposadr[j]]*10000)))
        opening.append(int(counts.sum()))
        if i in closing:
            continue
        touched = Sensors.contacts(sensor,tag)
        time_s = float(z["t"][i])
        if touched < 2:
            missing.append(time_s)
        if any(int(g) in sensor.pad_alias and sensor.pad_alias[int(g)] in sensor.pads
               for g in d.contact.geom.ravel()):
            extras.append(time_s)
    command = z["ctrl"][ticks][:,ids]
    raw = z["qpos"][ticks][:,m.jnt_qposadr[j]].sum(axis=1)*1000.
    require(np.isfinite(command).all() and command.shape==(len(ticks),2))
    bounds = envelope(opening[:2],opening[2:],band)
    return dict(**bounds,possible_s=z["t"][ticks][bounds["possible"]].tolist(),
                missing_pair_s=missing,tip_or_strip_s=extras,carry_samples=len(ticks),
                raw_range_mm=[float(raw.min()),float(raw.max())],
                control_range=[float(command.min()),float(command.max())],
                all_minus_9=bool(np.all(command==-9.)),first_scored_loss=record["first_loss"],
                tape=record["tape"])


def review():
    raw = read(ROOT/"cx/results/cxplace03_hold.json")
    require(sha(raw)==HOLD and json.loads(raw)["source"]==sha(read(Path(mug_hold.__file__))))
    subset = frozen.activate()
    from fable.recover import DEFAULTS
    band = int(round(DEFAULTS["carry_gap"]*10000))
    require(band==25 and DEFAULTS["window"]==24 and DEFAULTS["carry_ticks"]==4 and
            DEFAULTS["feedback_ms"]==20)
    rows = []
    for cell, rec in zip(mug_return.CELLS,json.loads(raw)["rows"],strict=True):
        action = read(ROOT/("cx/results/cxplace03_"+cell+".json"))
        require(rec["cell"]==cell and sha(action)==rec["action_sha256"])
        current = json.loads(action)
        old = mug_return.original(cell)
        method = {}
        for key,src,tape,duration in (
                ("S",ROOT/".local/cxsense/cxview02",old["tape"],old["duration"]),
                ("integrated",twin.BASE/current["guard"]["folder"],current["tape"],current["values"]["seconds"])):
            witness = rec["methods"][key]
            require(tape["sha256"]==witness["tape"] and tape["frames"]==witness["frames"])
            z = replay.unpack(src,dict(tape=tape,duration=duration))
            with tempfile.NamedTemporaryFile(dir=ROOT/".local/cxcloth",suffix=".mjb") as file:
                file.write(z["model"].tobytes())
                file.flush()
                method[key] = sample(mj.MjModel.from_binary_path(file.name),z,witness,band)
        rows.append(dict(cell=cell,methods=method))
    return dict(hold=HOLD,source=sha(read(Path(__file__))),subset=subset,rows=rows,
                actuator_sample_rate_Hz=20,band_mm=band/10,additional_task_rows=0,dynamics_steps=0)


if __name__=="__main__":
    from . import cool
    require(os.sched_getaffinity(0)=={28} and os.getpriority(os.PRIO_PROCESS,0)==15 and
            os.environ.get("CUDA_VISIBLE_DEVICES")=="" and Path(sys.prefix)==ROOT/".venv" and
            mj.__version__=="3.3.7")
    if not sys.argv[1:]:
        cool.MODULES += ("cx.mug_opening",)
        sys.argv[1:] = ["--light","cx.mug_opening","read"]
        cool.main()
    else:
        require(sys.argv[1:]==["read"])
        print(json.dumps(review(),allow_nan=False,indent=2))
