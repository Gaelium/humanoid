"""Privileged Cartesian requests and inverse kinematics for the flat-table fold."""
import numpy as np

from .fingers import blend,tips
from .machine import inverse,DESIGNS,BOUNDS


def times(c):
    travel=c["travel"]
    start=3.80
    release=start+travel+.16
    retreat=release+1.30
    duration=retreat+2.12
    return dict(start=start,crest=start+travel/2,down=start+travel,
                release=release,retreat=retreat,duration=duration)


def request(c,t):
    w=times(c)
    t=np.asarray(t,dtype=float)
    length,width=c["size"]
    span=c.get("half_span",width*.5-.056)
    opening=c.get("opening",.036)
    approach=blend(t,.10,.52)
    pinch=blend(t,.68,1.68)
    lift=blend(t,1.87,3.05)
    release=blend(t,w["release"],w["release"]+1.22)
    leave=blend(t,w["retreat"],w["retreat"]+1.50)
    fold=blend(t,w["start"],w["down"])
    enter=blend(t,w["start"],w["crest"])
    exit_=blend(t,w["crest"],w["down"])
    spread=blend(t,3.14,3.78)
    gap=opening*(1.-pinch)+c.get("minimum",.0008)*(pinch-release)+c.get("release_gap",.048)*release
    effort=blend(t,1.55,1.75)-blend(t,w["release"]-.05,w["release"]+.04)
    spin=c.get("spin",5.)*(blend(t,.64,.84)-blend(t,1.52,1.71))
    spin-=c.get("backspin",0.)*(blend(t,w["release"],w["release"]+.1)-
                                blend(t,w["release"]+.25,w["release"]+.35))
    sx=-length*.5+c["inset"]
    ex=length*.5+c.get("exit_offset",0.)
    # Pay in part of the initially flat length while raising the edge.
    # This leaves the requested final x independent of the lift compensation.
    feed=c.get("feed",0.)*lift*(1.-fold)
    feed+=c.get("release_shift",0.)*release
    peak=c.get("height",length*.44)
    high=c.get("release_height",.018)
    arc=.068*lift+(peak-.068)*enter+(high-peak)*exit_+.103*leave
    result=[]
    claws=tips(c)
    for hand in (1,-1):
        for sign,tip in zip((-1,1),claws):
            x=sx+(ex-sx)*fold+feed+sign*(gap*.5+tip.support[0])
            y=hand*(span+c.get("splay",.0005)*spread)
            z=2*c["radius"]+tip.support[2]+(.02*(1.-approach)-c.get("preload",1.8)/tip.kz*approach)*(1.-lift)+arc
            close=sign*c.get("squeeze",2.3)*effort
            omega=sign*spin*int(tip.drive)
            result.append(np.stack([x,y,z,close,omega],axis=-1))
    return np.stack(result,axis=-2)


def velocity(q,dt):
    return np.diff(q[:,:,:3],axis=0)/dt


def plan(c):
    dt=c["dt"]
    t=np.arange(round(times(c)["duration"]/dt)+1)*dt
    q=request(c,t)
    return q,velocity(q,dt)


def palms(c,q):
    claws=tips(c)
    if not np.array_equal(claws[0].support,claws[1].support):
        raise ValueError("Wrist projection for symmetric shoes only")
    out=np.zeros((len(q),2,6))
    # An 18 mm wheel lies just past the main face for this provisional mount.
    mount=.029+claws[0].half[2] if claws[0].body in ("roller","capsule") else 0.
    for i in range(2):
        out[:,i,:3]=q[:,2*i:2*i+2,:3].mean(axis=1)+[.54,0.,.82+mount]
    out[:,:,4:]=np.pi/2
    return out


def check(c):
    dt=.005
    t=np.arange(round(times(c)["duration"]/dt)+1)*dt
    q=request(c,t)
    return check_path(c,q,dt)


def check_path(c,q,dt):
    """Project every requested sample onto both arm workspaces before running."""
    design=DESIGNS[c["design"]]
    v=velocity(q,dt)
    opening=np.max(abs(v[:,1::2,0]-v[:,::2,0]))*.5
    down=np.max(-v[:,:,2])
    pose=palms(c,q)
    joints=[]
    gap=[]
    for hand,side in enumerate((1,-1)):
        points,margins=zip(*(inverse(design,side,p) for p in pose[:,hand]))
        gap.append(min(margins))
        joints.append(points)
    joints=np.array(joints)
    limits=BOUNDS.copy()
    limits[0,0]=design.zmin
    if "check_gears" in c:
        from .wrist_load import Plant
        gears=Plant("m1",True,c["check_gears"])
        for index in range(3):
            limits[3+index]=gears.bounds(index,limits[3+index])
    slack=np.min(np.minimum(joints-limits[:,0],limits[:,1]-joints),axis=(0,1))
    ratio=np.max(abs(np.diff(joints,axis=1)/dt)/np.asarray(design.velocity),axis=(0,1))
    clearance=np.min(pose[:,0,1]-pose[:,1,1])-2*max(.052,tips(c)[0].half[1])
    ok=min(*gap,*slack,clearance)>0 and ratio.max()<=1. and opening<.04001 and down<.12001
    return dict(reach_mm=min(gap)*1000,joint_margin=slack,speed_ratios=ratio,
                hand_clearance_mm=clearance*1000,closure_m_s=opening,down_m_s=down,feasible=bool(ok))
