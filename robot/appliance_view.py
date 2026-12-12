"""Optical checks at a surveyed dishwasher station and isolated sightline experiment."""
import math

import mujoco as mj
import numpy as np

from . import appliance as app,depth
from .register import Missing
from .ledger import digest

EYES=((-0.38,-1.345,1.10),(.105,-1.585,1.09),(.35,-1.56,1.65))
CAMERAS=tuple(depth.Camera(e,(.62,-.10,.648)) for e in EYES)
TRAY=(.43,.242,.85)
BASKET=(.68,-.090,.31)
SIZES={.110:.010,.120:.012}


def spindle(points,center,radius,width):
    """Identify a horizontal cylinder from its exposed circular profile."""
    xyz=points-np.array(center)
    region=xyz[(abs(xyz[:,1])<width)&(np.linalg.norm(xyz[:,[0,2]],axis=1)<radius+.012)]
    arc=region[:,[0,2]]
    if len(arc)<24 or np.ptp(region[:,1])<.025:
        raise Missing("occluded")
    offset=np.zeros(2)
    for i in range(5):
        q=arc-offset
        d=np.maximum(.0001,np.linalg.norm(q,axis=1))
        weight=np.sqrt(.002/np.maximum(.002,abs(d-radius)))
        offset+=np.linalg.lstsq(q/d[:,None]*weight[:,None],(d-radius)*weight,rcond=None)[0]
    e=np.median(abs(np.linalg.norm(arc-offset,axis=1)-radius))
    if e>.004 or np.linalg.norm(offset)>.010:
        raise Missing("misaligned")
    return dict(points=len(arc),fit_mm=e*1000,dx_mm=offset[0]*1000,dz_mm=offset[1]*1000)


def fixture(points,stage):
    closed=stage=="closed"
    sleeve=(.832,-.504,.755) if closed else (.326,-.504,.161)
    features={}
    for name,p,r,w in (("sleeve",sleeve,.014,.070),
           ("bar",(.414 if stage=="out" else .924,-.165,.394),.013,.110)):
        if closed and name=="bar":
            continue
        try:
            features[name]=spindle(points,p,r,w)
        except Missing as err:
            features[name]=str(err)
    return features


def disc(points,slot,record=None):
    """Estimate the disc top and lateral offset from its exposed upper face.
    A catalogue maps diameter to thickness. Camera is on the minus-y side.
    """
    x,y,z=(points-np.asarray(slot)).T
    keep=(abs(x)<.147)&(abs(y)<.039)&(z>.122)&(z<.27)
    if record is not None:
        record.update(slot_m=list(slot),points=int(np.sum(keep)))
    if np.sum(keep)<260:
        raise Missing("rim")
    a,b,h=x[keep],y[keep],z[keep]
    top=np.percentile(h,99.3)
    r=min(SIZES,key=lambda rad:abs(2*rad-top))
    if record is not None:
        record.update(top_mm=top*1000,max_mm=h.max()*1000,radius_mm=r*1000,
                      margin_mm=7.-abs(2*r-top)*1000)
    if abs(2*r-top)>.007:
        raise Missing("size")
    # For an upright filled disc the front face spans the projected diameter.
    lo,hi=np.percentile(a,[1.,99.])
    if hi-lo<1.70*r:
        raise Missing("width")
    dx=.5*(lo+hi)
    dy=np.median(b)+SIZES[r]*.5
    if abs(dx)>.024 or abs(dy)>.016 or np.percentile(abs(b-np.median(b)),90)>.012:
        raise Missing("tilted")
    return dict(dx=dx,dy=dy,radius=r,top=top,points=len(a))


def static(c):
    """Initialize a separate still. This code is never called in a cycle."""
    from .cycle import build
    from .machine import inverse
    b,m,v,xml,plan,*_=build(c)
    stage=c["stage"]
    if stage!="closed":
        v.joint("panel").qpos[0]=app.SWING
        phase=plan[2] if stage=="out" else plan[0]
        q,_=inverse(b.d,-1,phase.pose(phase.path.duration),app.BASE)
        for name,a in zip(b.names[6:],q):
            v.joint(name).qpos[0]=a
        v.joint("bweight").qpos[0]=1.63-q[0]
        if stage=="out":
            v.joint("basket").qpos[0]=app.STROKE
            if c["task"]=="unload":
                v.joint("plate").qpos[0]-=app.STROKE
        mj.mj_forward(m,v)
    return m,v,xml


def solve(c,row,capture=None):
    m,v,xml=static(c)
    row["assets_sha256"]=digest(xml.encode())
    cam=CAMERAS[c["view"]]
    sensor=depth.Synthetic(cam,c["seed"])
    z=sensor.read(m,v)
    points=cam.cloud(z)
    features=fixture(points,c["stage"])
    metrics=dict(frame_sha256=digest(z.tobytes()),valid=len(points),supports=features)
    events=[k+"_"+d for k,d in features.items() if isinstance(d,str)]
    if c["task"]=="load" or c["stage"]=="out":
        try:
            seen=disc(points,TRAY if c["task"]=="load" else BASKET)
            delta=math.hypot(seen["dx"]-c["dx"],seen["dy"]-c["dy"])
            metrics.update(estimate=seen,error_mm=delta*1000)
            if delta>.005:
                events.append("location")
            if seen["radius"]!=c["radius"]:
                events.append("template")
        except Missing as err:
            events.append(str(err))
    row.update(events=events,outcome="fail" if events else "pass",metrics=metrics,
               cause="perception" if events else "none")


def empty(points,slot):
    x,y,z=(points-np.array(slot)).T
    if np.sum((abs(x)<.125)&(abs(y)<.026)&(z>.128)&(z<.252))>40:
        raise Missing("occupied")


def assess(points,task,checkpoint,radius=None,record=None):
    """The decision uses only a range cloud, fixture drawing and program state."""
    stage={"initial":"closed","dooropen":"open","rackout":"out","transfer":"out",
           "rackin":"open","doorclose":"closed"}[checkpoint]
    features=fixture(points,stage)
    for name,result in features.items():
        if isinstance(result,str):
            raise Missing(name+"_"+result)
    load=task=="load"
    source,target=(TRAY,BASKET) if load else (BASKET,TRAY)
    moved=checkpoint in ("transfer","rackin","doorclose")
    visible=stage=="out" or load!=moved
    if visible:
        item=disc(points,target if moved else source,record)
        if radius is not None and radius!=item["radius"]:
            raise Missing("changed_size")
        if moved and (abs(item["dx"])>.015 or abs(item["dy"])>.008):
            raise Missing("placement")
        features["item"]=item
    if stage=="out" or load==moved:
        empty(points,source if moved else target)
    return features


class Checkpoints:
    """Read at most two stationary frames, recording each veto and end estimate."""
    def __init__(self,sensor,task,diagnostic=None):
        self.sensor=sensor
        self.task=task
        self.radius=None
        self.log={}
        self.repeats=0
        self.diagnostic=diagnostic

    def observe(self,m,v,key):
        item=self.log[key]=dict(faults=[])
        for count in range(2):
            self.repeats+=count
            z=self.sensor.read(m,v)
            item["frame_sha256"]=digest(z.tobytes())
            stats=None
            if self.diagnostic is not None:
                stats=dict(key=key,index=count,frame_sha256=item["frame_sha256"])
                self.diagnostic.append(stats)
            try:
                seen=assess(self.sensor.cam.cloud(z),self.task,key,self.radius,stats)
                item.update(seen)
                if "item" in seen:
                    self.radius=seen["item"]["radius"]
                return True
            except Missing as err:
                item["faults"].append(str(err))
                if stats is not None:
                    stats.update(fault=str(err))
        return False
