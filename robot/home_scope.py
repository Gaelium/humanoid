"""Whole-machine geometric screen. A positive result is an endpoint opportunity only."""
from dataclasses import dataclass,replace
from math import hypot

import numpy as np

from . import home_domain as domain,home_motion as motion,home_layout as layout
from .machine import AHA,DESIGNS,BOUNDS
from .ledger import canonical,digest

TWIN=DESIGNS["packed155"]
CLEAR_LIFT=.223+.062+.005
BUDGET_GAP=.005


@dataclass(frozen=True)
class Geometry:
    key:str
    machine:object
    minimum:float
    drop:float=0.


VARIANTS=(
    Geometry("aha",AHA,AHA.zmin),
    Geometry("twin",TWIN,TWIN.zmin),
    Geometry("clear",TWIN,CLEAR_LIFT),
    Geometry("suspended",TWIN,CLEAR_LIFT,.115),
    Geometry("outboard",replace(TWIN,shoulder=.235),.170),
    Geometry("longer",replace(TWIN,link=.405),CLEAR_LIFT),
)
PROBLEMS=("reach","low","high","shoulder","elbow","yaw","pitch","roll","aperture")


def floor_bound():
    # Intentionally gives the farthest nose the full heel half-width too.
    radius=hypot(TWIN.offset+.029,.060+.016+.003,.052)
    return dict(radius_mm=radius*1000,nominal_mm=(TWIN.zmin-radius)*1000,
                clear_mm=(CLEAR_LIFT-radius)*1000,vertical_mm=(TWIN.zmin-TWIN.offset-.029)*1000)


def goals(d):
    z=dict(d,strategy="arc")
    pairs=motion.targets(z)
    poses=np.stack([p for _,p in pairs])
    if d["item"]=="pile":
        poses[:,2]+=max(0.,d["dims"][2]-.006)
    return np.array([i for i,_ in pairs]),poses,motion.contact(z)[1]


def assess(d):
    """All variants, three prospective stops and all mandatory contact endpoints."""
    side,pose,width=goals(d)
    offsets=np.array(domain.offsets(d))
    shape=(len(VARIANTS),len(offsets),len(side))
    def by_model(fn):
        return np.array([fn(g) for g in VARIANTS])[:,None,None]
    axis=pose[:,3]
    link=by_model(lambda g:g.machine.link)
    offset=by_model(lambda g:g.machine.offset)
    lateral=by_model(lambda g:g.machine.shoulder)
    drop=by_model(lambda g:g.drop)
    minimum=by_model(lambda g:g.minimum)
    dx=offset*np.cos(pose[:,4])
    x=pose[:,0]-offsets[None,:,None]-dx*np.cos(axis)-by_model(lambda g:g.machine.x0)
    y=pose[:,1]-lateral*side-dx*np.sin(axis)
    r=np.hypot(x,y)
    alpha=np.arccos(np.minimum(1.,r/(2.*link)))*side
    shoulder=np.arctan2(y,x)+alpha
    yaw=(axis-shoulder+2.*alpha+np.pi)%(2.*np.pi)-np.pi
    z=pose[:,2]+offset*np.sin(pose[:,4])+drop
    limits=np.broadcast_to(motion.limits(dict(layout.machine())),(len(VARIANTS),1,1,6,2)).copy()
    limits[0]=BOUNDS
    q=np.stack(np.broadcast_arrays(z,shoulder,-2.*alpha,yaw,pose[:,4],pose[:,5]),axis=-1)
    margin=np.minimum(q-limits[...,0],limits[...,1]-q)
    assert q.shape==shape+(6,)
    span=by_model(lambda g:.120 if g.key=="aha" else .104)
    gaps=np.stack(np.broadcast_arrays(2.*link-r,z-minimum,limits[...,0,1]-z,
                   *[margin[...,i] for i in range(1,6)],span-width-.004),axis=-1)
    worst=gaps.min(axis=2)
    valid=(worst>=-1e-9).all(axis=-1)
    result={}
    for j,g in enumerate(VARIANTS):
        viable=np.flatnonzero(valid[j])
        # Prefer no motion change. If all options fail record every failure of
        # the stop that misses fewest limits. Equal counts prefer the first.
        i=int(viable[0] if len(viable) else (worst[j]<-1e-9).sum(axis=-1).argmin())
        result[g.key]=dict(fixed=bool(valid[j,0]),any_stop=bool(len(viable)),
                           shift_mm=offsets[i]*1000,flags=[p for p,v in zip(PROBLEMS,worst[j,i])
                                                         if v< -1e-9],
                           limits_mm=1000.*worst[j,i,[0,1,2,-1]])
    # Additional conflicts depend on the fitted Twin housing. Keep separate
    # from the common kinematic comparison where a comparator shell is unknown.
    hand_gap=None
    if motion.two_hands(dict(d,strategy="arc")) or d["item"] in ("towel","pile"):
        hand_gap=(np.linalg.norm(pose[0,:2]-pose[4,:2])-.164)*1000.
    head=None
    if d["item"]=="shelf":
        head=(d["headroom"]-(pose[1,2]-d["z"])-.158)*1000.
    return dict(geometry=result,hand_gap_mm=hand_gap,headroom_mm=head,
                support_margin_mm=min(domain.support(d),default=1.)*1000.)


def solve(c,row,capture=None):
    if capture or c["mode"]!="M" or c["design"]!="packed155":
        raise ValueError("Endpoint screen only")
    d=domain.conditions(c)
    row["assets_sha256"]=digest(canonical(d).encode())
    result=assess(d)
    events=result["geometry"]["clear"]["flags"].copy()
    if result["support_margin_mm"]<0:
        events.insert(0,"support")
    row.update(metrics=result,events=events,event_s={k:0. for k in events},
               outcome="fail" if events else "pass",cause="reference" if events else "none")
