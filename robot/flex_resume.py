"""Resume a slow native MuJoCo flex pile at a complete control boundary.

Only explicit numeric state and JSON are accepted. Rebuild every model and
observer from the same registered source first. Keep MuJoCo views attached.
"""
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from . import home
from .ledger import ROOT,digest,canonical
from .shell_resume import pack,unpack,plain,SCALARS

PHYSICS=mj.mjtState.mjSTATE_INTEGRATION
TASK=[k for k in SCALARS if k!="outside"]+["patches"]
MOTION="cmd wrist_target raw next nominal_saturated reach viol slew last rms peak speed samples saturated actual_limit"
WATCH="loads slip max_moment max_force margin static events consecutive t delta"
SERIAL="q v skew total frame count"


def update(source,target):
    """Apply nested observer records in place. Some are shared with the control loop."""
    for key,value in source.items():
        if isinstance(value,dict) and isinstance(target.get(key),dict):
            update(value,target[key])
        else:
            target[key]=value


def fields(obj,keys):
    return {k:getattr(obj,k) for k in keys.split()}


def restore(obj,values):
    for name,item in values.items():
        old=getattr(obj,name,None)
        if isinstance(old,np.ndarray):
            old[:]=item
        elif isinstance(old,dict):
            update(item,old)
        else:
            setattr(obj,name,item)


class FlexState:
    def __init__(self,row,task,wrist,guides,metrics,root=None):
        self.task,self.w,self.g,self.metrics=task,wrist,guides,metrics
        self.mon=task.mon
        self.m,self.v=self.mon.m,self.mon.v
        self.d=wrist.drive
        self.read=guides.audit.readers
        self.servo=self.mon.servo
        assert task.z["mode"]=="M" and not self.m.nplugin and self.d.every==20
        assert all(r.poll is not None and r.cartridge is None for r in self.read)
        self.token=digest(canonical({k:row[k] for k in ("revision","config_sha256","assets_sha256","case")}).encode())
        self.run=row["id"]
        self.path=(Path(root) if root else ROOT/".local"/"progress")/("flex-"+self.token+".npz")
        self.elapsed=0.
        self.n=0
        self.loaded=self.source=None

    def state(self):
        a=np.empty(mj.mj_stateSize(self.m,PHYSICS))
        mj.mj_getState(self.m,self.v,a,PHYSICS)
        return a

    def save(self,n,elapsed):
        if n%self.d.every or n!=self.w.n or any(r.tick!=n for r in self.read):
            raise ValueError("Flex checkpoint requires a complete control frame")
        meta=dict(token=self.token,run=self.run,steps=n,elapsed_s=elapsed,metrics=self.metrics,
                  state=home.state_hash(self.v),servo=fields(self.servo,MOTION),
                  observer=fields(self.mon,WATCH),first=getattr(self.mon,"first_pair",None),
                  prior={str(k):v for k,v in self.g.previous.items()},
                  poll=fields(self.d.poll,SERIAL),drive=fields(self.d,"used goal raw"),
                  reading=[(fields(r,"tick previous sq"),fields(r.loop,"goal demand command"),
                            fields(r.poll,"pending")) for r in self.read],
                  task={k:getattr(self.task,k) for k in TASK})
        data=dict(meta=json.dumps(meta,allow_nan=False,default=plain),solver=self.state(),
                  bias=self.v.qfrc_bias,loss=self.m.dof_frictionloss,
                  wrist=self.w.data[:,:n],drive=self.d.data[:,:n],
                  bounds=self.mon.clearance.bounds.least)
        for key in ("last","before","post"):
            item=getattr(self.task,key)
            if item is not None:
                data[key]=item
        return pack(self.path,data)

    def load(self):
        if not self.path.exists():
            return 0
        arrays,self.loaded=unpack(self.path)
        meta=json.loads(str(arrays["meta"]))
        n=meta["steps"]
        if (meta["token"]!=self.token or not 0<n<self.w.data.shape[1] or
                n%self.d.every or arrays["solver"].shape!=self.state().shape):
            raise ValueError("Wrong flex checkpoint")
        mj.mj_setState(self.m,self.v,arrays["solver"],PHYSICS)
        if home.state_hash(self.v)!=meta["state"] or abs(self.v.time-n*self.m.opt.timestep)>1.e-8:
            raise ValueError("Unmatched native state")
        # Bias is consumed before the next forward pass. The jaw model sets loss in-place.
        self.v.qfrc_bias[:]=arrays["bias"]
        self.m.dof_frictionloss[:]=arrays["loss"]
        self.w.data[:,:n]=arrays["wrist"]
        self.d.data[:,:n]=arrays["drive"]
        self.w.n=n
        update(meta["metrics"],self.metrics)
        restore(self.servo,meta["servo"])
        restore(self.mon,meta["observer"])
        if meta["first"] is not None:
            self.mon.first_pair=tuple(meta["first"])
        self.g.previous={int(k):v for k,v in meta["prior"].items()}
        self.mon.clearance.bounds.least[:]=arrays["bounds"]
        restore(self.d,meta["drive"])
        restore(self.d.poll,meta["poll"])
        self.d.poll.frame=np.asarray(self.d.poll.frame)
        for r,(values,loop,poll) in zip(self.read,meta["reading"],strict=True):
            restore(r,values)
            restore(r.loop,loop)
            restore(r.poll,poll)
        t=meta["task"]
        self.task.patches={int(j):(np.asarray(i,dtype=int),np.asarray(x)) for j,(i,x) in t.pop("patches").items()}
        restore(self.task,t)
        self.task.last[:]=arrays["last"]
        self.task.before=arrays.get("before")
        self.task.post=arrays.get("post")
        self.elapsed=meta["elapsed_s"]
        self.source=meta["run"]
        self.n=n
        return n

    def report(self):
        return dict(steps=self.n,prior_s=self.elapsed,source=self.source,sha256=self.loaded)
