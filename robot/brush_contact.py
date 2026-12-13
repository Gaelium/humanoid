"""Direction and depth of contact between finite capsules and a solid cylinder."""
import math
from itertools import product

import mujoco as mj
import numpy as np

from .contact_test import real,UM,ANGLES
from .ledger import digest
from . import sink

RAILS=("rail1","rail-1")
MODES=("original","tight","strict","single","legacy")


def nearest_segment(origin,direction,length,radius,half):
    """Return the closest segment point and vector to a capped local-Z cylinder.

    Half the squared distance to the convex solid has derivative
    direction dot (point minus projection). It is monotone on the
    closed segment. Clamped bisection includes endpoint minimizers.
    """
    if radius<=0. or half<=0. or length<0. or abs(direction@direction-1.)>1.e-9:
        raise ValueError("Invalid centerline or cylinder")
    def towards(t):
        x=origin+direction*t
        delta=x.copy()
        radial=math.hypot(x[0],x[1])
        delta[:2]*=max(0.,1.-radius/max(radius,radial))
        delta[2]=x[2]-min(half,max(-half,x[2]))
        return x,-delta
    a,b=-length,length
    if towards(a)[1]@direction<=0.:
        return towards(a)
    if towards(b)[1]@direction>=0.:
        return towards(b)
    for _ in range(54):
        t=(a+b)*.5
        if towards(t)[1]@direction>0.:
            a=t
        else:
            b=t
    return towards(.5*(a+b))


def reference(origin,direction,length,brush,radius,half):
    # The radius-neighborhood of a convex set has signed distance
    # d - brush at points outside that set. d is positive here.
    _,toward=nearest_segment(origin,direction,length,radius,half)
    d=np.linalg.norm(toward)
    if d<=1.e-10 or not np.isfinite(d):
        raise ValueError("The brush axis enters the plate, direction unresolved")
    return d-brush,toward/d


def oriented(contact,rail):
    if contact.geom[0]==rail:
        return contact.frame[:3].copy()
    if contact.geom[1]==rail:
        return -contact.frame[:3]
    raise ValueError("Unrelated contact")


def radial(point,origin,direction,length):
    offset=point-origin
    t=min(length,max(-length,direction@offset))
    vec=offset-direction*t
    return vec/np.linalg.norm(vec)


def measure(m,v,name):
    plate=v.geom("ceramic")
    rail=v.geom(name)
    back=plate.xmat.reshape(3,3).T
    axis=rail.xmat.reshape(3,3)[:,2]
    radius,h,_=m.geom("ceramic").size
    brush,length,_=m.geom(name).size
    gap,n=reference(back@(rail.xpos-plate.xpos),back@axis,length,brush,radius,h)
    expected=back.T@n
    hits=[]
    for contact in v.contact:
        if plate.id in contact.geom and rail.id in contact.geom:
            normal=oriented(contact,rail.id)
            out=radial(contact.pos,rail.xpos,axis,length)
            hits.append((float(expected@normal),float(out@normal),float(-contact.dist*1.e6)))
    api=mj.mj_geomDistance(m,v,rail.id,plate.id,.01,None)
    if not np.isfinite([gap,api,*expected,*np.ravel(hits)]).all():
        raise FloatingPointError("Invalid direction")
    shallow=gap>1.e-5
    peak=max((z for _,_,z in hits),default=0.)
    worst=min((min(a,b) for a,b,_ in hits),default=1.)
    return dict(gap_um=gap*1.e6,api_um=api*1.e6,hits=hits,reversed=worst<0.,
                angle=worst<.99,missing=not hits and gap<-1.e-5,
                spurious=bool(hits) and shallow,depth=bool(hits) and abs(peak+gap*1.e6)>10.,
                distance=abs(api-gap)>1.e-5)


def original(m,v,source):
    plate=m.geom("ceramic").id
    if "capsule" in source:
        # Live observer stores just the least aligned contact.
        rail=m.geom(source["geom"]).id
        return any(plate in z.geom and rail in z.geom and
                   abs(-1.e6*z.dist-source["depth_um"])<=1.e-6 and
                   np.max(abs(oriented(z,rail)-source["normal"]))<=1.e-6 and
                   np.max(abs(z.pos-source["point"]))<=1.e-6 for z in v.contact)
    raw=[]
    for z in v.contact:
        for k in RAILS:
            if plate in z.geom and m.geom(k).id in z.geom:
                raw.append((k,1.e6*-z.dist,z.frame[:3]))
    hits=source["hits"]
    return len(hits)==len(raw) and all(
        a["rail"]==k and abs(a["depth_um"]-d)<1.e-6 and np.max(abs(a["normal"]-n))<1.e-6
        for a,(k,d,n) in zip(hits,raw,strict=True))


def solve(c,row,capture=None):
    if capture is not None or c["algorithm"] not in (*MODES,"single_tight"):
        raise ValueError("Static pose comparison only")
    _,m,v,xml,*_=sink.build(dict(c["scene"],narrowphase=c["algorithm"]))
    if c.get("rail_only"):
        from .rail_mode import scope
        with scope(m) as info:
            grid(c,row,m,v,xml)
        row["metrics"].update(info)
    else:
        grid(c,row,m,v,xml)


def grid(c,row,m,v,xml):
    q=real(c["event"]["q"])
    v.qpos[:]=q
    mj.mj_forward(m,v)
    matched=original(m,v,c["event"])
    joint=v.joint("plate")
    start=joint.qpos.copy()
    direction=v.body("dish").xmat.reshape(3,3)[:,1].copy()
    samples=[]
    for angle,shift in product(ANGLES,UM):
        v.qpos[:]=q
        joint.qpos[:3]+=direction*shift*1.e-6
        if angle:
            x=angle*5.e-7
            mj.mju_mulQuat(joint.qpos[3:],start[3:],np.array([math.cos(x),math.sin(x),0.,0.]))
        mj.mj_forward(m,v)
        for rail in RAILS:
            samples.append(dict(rail=rail,shift_um=shift,angle_urad=angle,**measure(m,v,rail)))
    results={k:sum(r[k] for r in samples) for k in ("reversed","angle","missing","spurious","depth","distance")}
    bad=[k for k,n in results.items() if n and k!="distance"]
    if c["require_exact"] and not matched:
        bad.append("reproduction")
    row.update(assets_sha256=digest(xml.encode()),events=bad,event_s={k:0. for k in bad},
               outcome="fail" if bad else "pass",cause="simulation" if bad else "none",
               metrics=dict(backend="MuJoCo CPU",matched=matched,samples=len(samples),
                            **results,poses=samples))
