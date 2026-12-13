"""Approach both sides of the cut at the open hem, without grasp constraints."""
import numpy as np

from . import fold_path
from .fingers import blend,tips
from .garment_pattern import CUTS


def request(c,t):
    t=np.asarray(t,dtype=float)
    q=fold_path.request(c,t)
    # Fold path locates its initial contact at the top of one layer.
    lift=blend(t,1.87,3.05)
    dz=c["press_mm"]*.001-2*c["radius"]
    q[...,2]+=dz*(1.-lift[...,None])
    return q


def check(c):
    if c["model"]!="garment" or c["layers"]!=2 or c["mode"]!="M":
        raise ValueError("Use exactly two panels and a reference motion")
    x0,x1,y0,y1=CUTS[c["item"]][0]
    scale=c.get("scale",1.)
    np.testing.assert_allclose(c["size"],np.array([x1-x0,y1-y0])*.001*scale)
    if c["task"]=="return":
        if c["exit_offset"]!=c["inset"]-c["size"][0] or c["feed"] or c["release_shift"] or c["splay"]:
            raise ValueError("Lift and lower in place")
    else:
        raise ValueError("Unregistered garment motion")
    dt=.005
    q=request(c,dt*np.arange(1+round(fold_path.times(c)["duration"]/dt)))
    test=fold_path.check_path(c,q,dt)
    side=fold_path.palms(c,q)[:,:,1]
    gap=1000*(side[:,0]-side[:,1]).min()-164.
    under=[q[:,i,2]-f.support[2] for i,f in enumerate(tips(c)*2)]
    return dict(test,housing_gap_mm=gap,low_command_mm=1000*np.min(under),
                feasible=bool(test["feasible"] and gap>=2.))


def plan(c):
    dt=c["dt"]
    t=dt*np.arange(1+round(fold_path.times(c)["duration"]/dt))
    q=request(c,t)
    return q,fold_path.velocity(q,dt)
