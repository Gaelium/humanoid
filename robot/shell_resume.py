"""Restart long two-way runs from an atomic local checkpoint, without unpickling.

Replay reduced forces through the original rigid dynamics and controller. Check the
resulting MuJoCo state before accepting the saved textile state. This keeps the
camera, control and internal drive history out of the serialization format.
"""
import hashlib
import json
import os
from pathlib import Path

import numpy as np

from . import home
from .ledger import ROOT,digest,canonical


def plain(x):
    if isinstance(x,(np.ndarray,np.integer,np.floating,np.bool_)):
        return x.tolist()
    raise TypeError(type(x).__name__)


def signature(values):
    h=hashlib.sha256()
    for key,array in sorted(values.items()):
        a=np.asarray(array)
        if a.dtype.hasobject:
            raise ValueError("Only flat numerical buffers can be saved")
        h.update(canonical([key,list(a.shape),a.dtype.str]).encode())
        h.update(a.tobytes())
    return h.hexdigest()


def pack(path,values):
    """One replaceable progress file per immutable configuration and case."""
    path.parent.mkdir(parents=True,exist_ok=True)
    tmp=path.with_suffix(".next")
    sha=signature(values)
    with tmp.open("wb") as f:
        np.savez(f,**values,sha256=sha)
        f.flush()
        os.fsync(f.fileno())
    tmp.replace(path)
    return sha


def unpack(path):
    with np.load(path,allow_pickle=False) as saved:
        values={name:saved[name] for name in saved.files}
    sha=str(values.pop("sha256"))
    if sha!=signature(values):
        raise ValueError("Inconsistent checkpoint digest")
    return values,sha


def buffers(s):
    load,contact,hand=s.operators
    assert hand.period%contact.period==0
    # Every exchange refits both trees at substep zero. Origins, bounds, candidate
    # lists and the per-step force and wrench accumulators are rebuilt from x.
    return dict(x=s.x,v=s.v,clock=s.clock,high=s.high,plane=load.slip,plane_high=load.high,
                cloth=contact.slip,peers=contact.peers,cloth_high=contact.high,finger=hand.memory,finger_high=hand.high)


SCALARS=("width slip second other_lift other_drag indent strain peak high_force iterations "
         "peak_other end_speed tail peak_speed min_z dock initial_slide end_gap earliest "
         "acquisition dwell grasp_frames trace at_hold outside").split()
ARRAYS=("x","last","before","post","forces")


def pickup_state(task):
    values={k:getattr(task,k) for k in SCALARS}
    values["patches"]=task.patches
    if hasattr(task,"turn"):
        values["turn"]=task.turn.state
    return values


def restore_pickup(task,record,arrays):
    if hasattr(task,"turn"):
        task.turn.state=record["turn"]
    for name in SCALARS:
        setattr(task,name,record[name])
    for name in ARRAYS:
        setattr(task,name,arrays.get("w_"+name))
    task.patches={int(j):(np.array(ids,dtype=int),np.array(offsets))
                  for j,(ids,offsets) in record["patches"].items()}


class Progress:
    def __init__(self,row,activate,steps,arm,root=None):
        info={key:row[key] for key in ("revision","config_sha256","assets_sha256","case")}
        self.token=digest(canonical(info).encode())
        self.path=(Path(root) if root is not None else ROOT/".local"/"progress")/(self.token+".npz")
        self.run=row["id"]
        self.start=activate
        self.stop=steps
        self.rewind=0
        self.meta={}
        self.loaded=None
        self.history=np.empty((steps-activate,arm.n,3,3),dtype=np.float64)
        if self.path.exists():
            values,self.loaded=unpack(self.path)
            self.meta=json.loads(str(values["meta"]))
            size=self.meta["steps"]
            if (self.meta["token"]!=self.token or self.meta["activate"]!=activate or
                size+activate>=steps or size<1 or self.history[:size].shape!=values["journal"].shape):
                raise ValueError("Checkpoint not for the same simulation")
            self.rewind=size
            self.history[:size]=values.pop("journal")
            self.values=values

    def step(self,i,s,hand):
        j=i-self.start
        if j<self.rewind:
            return hand.step(s,self.history[j])
        if not hand.step(s):
            return False
        self.history[j]=hand.reduced
        return True

    def again(self,i):
        return self.start<=i<self.start+self.rewind

    def recover(self,i,s,task,peak):
        """Call on sampled ticks after updating sensors and the rigid monitor."""
        if task.z["task"]=="sock":
            task.width=min(task.width,task.wheel.actual(task.mon.v,task.servo))
            task.mon.flag("wheel_width",task.width<.005)
        if i+1!=self.start+self.rewind:
            return
        if home.state_hash(task.mon.v)!=self.meta["rigid"]:
            raise RuntimeError("Rigid prefix replay does not match the checkpoint")
        for key,target in buffers(s).items():
            target.assign(self.values[key])
        if int(s.clock.numpy()[0])!=self.rewind*s.operators[-1].period:
            raise ValueError("Checkpoint clocks disagree")
        restore_pickup(task,self.meta["task"],self.values)
        peak[:]=self.meta["peak"]
        self.values=None

    def save(self,i,s,task,peak):
        size=i+1-self.start
        if size<=self.rewind or i+1>=self.stop:
            return
        meta=dict(run=self.run,token=self.token,steps=size,activate=self.start,
                  task=pickup_state(task),peak=peak,rigid=home.state_hash(task.mon.v))
        data=dict(meta=json.dumps(meta,default=plain,allow_nan=False),journal=self.history[:size])
        for key,target in buffers(s).items():
            data[key]=target.numpy()
        for k in ARRAYS:
            v=getattr(task,k)
            if v is not None:
                data["w_"+k]=v
        pack(self.path,data)

    def report(self):
        return dict(replayed_rigid_steps=self.rewind,source=self.meta.get("run"),sha256=self.loaded)
