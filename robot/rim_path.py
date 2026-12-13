"""Align radial, opposed jaws with the actual frustum normals of the vessel."""
from math import atan2,cos,pi,sin
import numpy as np

from . import home_motion as motion


def contact(d):
    k=d["item"]
    if k not in ("plate","bowl"):
        raise ValueError("Tilted approach requires a rim")
    width,_,h,_=d["dims"]
    r=width*.5
    base_fraction=(.64 if k=="bowl" else .84)
    if d.get("shape")=="variant":
        base_fraction=.58 if k=="bowl" else .80
    base_fraction=d.get("base_fraction",base_fraction)
    tilt=atan2(r*(1.-base_fraction),h-.004)
    if d.get("clearance"):
        # The guide is 150 mm wide. Inclining it by the entire slope
        # on a shallow plate can drive the lower corner into the table.
        tilt=min(tilt,.775)
    # The surface of the right circular frustum in the room model
    # lies along an axis pitched by tilt away from the vertical.
    depth=.026 if k=="bowl" else min(.012,.48*h)
    inset=0.
    if d.get("shallow"):
        # Keep the 104 mm heel above the lip. The curved inner wall
        # needs extra space on the inside at +-32 mm lateral position.
        depth=min(.010,.42*h)
        inset=.003
    back=.029-depth
    g=np.array([0.,r-.004+back*sin(tilt)-inset*cos(tilt)])
    xy=motion.rotate(d["yaw"],g)+[d["x"],d["y"]]
    first=np.array([*xy,d["z"]+h+back*cos(tilt)+inset*sin(tilt),d["yaw"]-pi/2,pi/2-tilt,-pi/2])
    force=6.
    if d.get("trim_force"):
        # Four faces, 1.6 times dynamic weight at 10.7 m/s². This
        # assumes symmetric load sharing and the reference friction.
        force=max(4.5,min(6.,1.6*d["dims"][3]*10.7/(4.*d["mu"])))
    return first,.008,force,g


def targets(d):
    first,_,_,g=contact(d)
    drop,turn=motion.destination(d)
    poses=[]
    height=.054 if d.get("clearance") else motion.RAISE
    for sign in (1,-1):
        entry=first.copy()
        entry[3]=d["yaw"]-sign*pi/2
        entry[:2]=[d["x"],d["y"]]+sign*motion.rotate(d["yaw"],g)
        end=entry.copy()
        end[:2]=drop[:2]+sign*motion.rotate(d["yaw"]+turn,g)
        end[3]+=turn
        poses.extend((sign,p) for p in (entry,motion.moved(entry,z=height),
                                        motion.moved(end,z=height),end))
    return poses


def transfer(d,pair):
    center=pair[:,:2].mean(axis=0)
    offset=motion.rotate(pair[0,3]+pi/2,contact(d)[-1])
    pair[0,:2],pair[1,:2]=center+offset,center-offset

def runway(targets):
    from .machine import rot
    out={}
    if set(targets)!={"a","b"}:
        raise ValueError("Use opposing jaws on the rim")
    for tag,q in targets.items():
        pose=q.copy()
        pose[:3]-=.039*rot(*pose[3:])[:,0]
        out[tag]=pose
    return out
