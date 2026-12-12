"""Static contact regression at stored configurations. No motion is integrated."""
from itertools import product
import math

import mujoco as mj
import numpy as np

from . import sink,witness
from .ledger import digest

UM=(0.,.01,-.01,.1,-.1,.5,-.5,1.,-1.,2.,-2.,10.,-10.,100.,-100.)
ANGLES=(0.,5.,-5.,50.,-50.)
MODES=("original","tight","strict","single","legacy","polygon")
SIGNS=np.array(list(product((-1,1),repeat=3)))


def real(data):
    return np.array([float.fromhex(x) for x in data])


def certificate(center,rotation,size,plate,axis,h,r):
    """Upper bound on possible penetration and lower bound from inside points, m."""
    w=center-plate
    gap=abs(w@axis)-np.abs(rotation.T@axis)@size-h
    corners=(SIGNS*size)@rotation.T+w
    z=corners@axis
    d=np.linalg.norm(corners-z[:,None]*axis,axis=1)
    inside=np.max(np.minimum(h-np.abs(z),r-d))
    return gap,max(0.,inside)


def measure(m,v,plate,pad,c):
    p=v.body("dish")
    # Use the same geometric cylinder axis for either representation.
    # Account for the small difference between MJCF's 1.5707963268 and pi/2.
    phi=1.5707963268
    n=p.xmat.reshape(3,3)@np.array([0.,math.sin(phi),-math.cos(phi)])
    r=c["radius"]
    if c["narrowphase"]=="polygon":
        r=r*math.cos(math.pi/witness.SIDES)-5.e-8  # allow vertex rounding
    gap,inside=certificate(v.geom_xpos[pad],v.geom_xmat[pad].reshape(3,3),m.geom_size[pad],
                           p.xpos,n,c["thickness"]/2,r)
    hits=[z.dist for z in v.contact if plate in z.geom and pad in z.geom]
    dist=mj.mj_geomDistance(m,v,plate,pad,.01,None)
    if not np.isfinite([gap,inside,*hits,dist]).all():
        raise FloatingPointError("Invalid contact")
    # Strictly dimensional thresholds. No reliance on rounded report values.
    excess=max(0.,gap-min(hits)) if hits else 0.
    wrong=bool(hits and gap>1.e-5)
    missing=bool(not hits and inside>1.e-5)
    err=max(0.,gap-dist,dist+inside if inside>0. else 0.)
    return dict(gap_um=1.e6*gap,inside_um=1.e6*inside,hits_um=[1.e6*d for d in hits],
                distance_um=1.e6*dist,over_um=1.e6*excess,err_um=1.e6*err,
                too_deep=excess>1.e-4,wrong=wrong,missing=missing,unreliable=err>1.e-4)


def solve(c,row,capture=None):
    if capture is not None:
        raise ValueError("Static contact test has no footage")
    strategy=c["algorithm"]
    conf=dict(c["scene"],narrowphase=strategy)
    _,m,v,xml,*_=sink.build(conf)
    sample=c["pose"]
    q=real(sample["q"])
    v.qpos[:]=q
    mj.mj_forward(m,v)
    plate=m.geom("ceramic").id
    pad=m.geom(sample["geom"]).id
    if m.geom_type[pad]!=int(mj.mjtGeom.mjGEOM_BOX):
        raise ValueError("Requires the rectangular backing pad")
    body=v.body("dish")
    joint=v.joint("plate")
    t0=joint.qpos.copy()
    n=body.xmat.reshape(3,3)[:,1].copy()
    outward=math.copysign(1.,(body.xpos-v.geom_xpos[pad])@n)*n
    pose=np.r_[v.geom_xpos[pad],v.geom_xmat[pad],body.xpos,n]
    delta=np.abs(pose-real(sample["pad_pose"]+sample["dish_pose"]))
    if not np.isfinite(delta).all() or delta.max()>1.e-12:
        raise ValueError("Source pose changed")
    results=[]
    for angle,sep in product(ANGLES,UM):
        v.qpos[:]=q
        joint.qpos[:3]+=outward*sep*1.e-6
        if angle:
            x=angle*5.e-7
            dq=np.array([math.cos(x),math.sin(x),0.,0.])
            mj.mju_mulQuat(joint.qpos[3:],t0[3:],dq)
        mj.mj_forward(m,v)
        results.append(dict(sep_um=sep,angle_urad=angle,**measure(m,v,plate,pad,conf)))
    outcomes={k:sum(r[k] for r in results) for k in ("too_deep","wrong","missing","unreliable")}
    bad=[k for k,z in outcomes.items() if z]
    row.update(assets_sha256=digest(xml.encode()),events=bad,event_s={k:0. for k in bad},
               outcome="fail" if bad else "pass",cause="simulation" if bad else None,
               metrics=dict(backend="MuJoCo CPU",samples=len(results),max_pose_delta_pm=1.e12*delta.max(),
                   max_over_um=max(r["over_um"] for r in results),max_error_um=max(r["err_um"] for r in results),
                   hits=sum(bool(r["hits_um"]) for r in results),**outcomes,poses=results))
