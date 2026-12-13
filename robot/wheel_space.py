"""Geometric guard for a full-width tire and the hub on the loaded side."""
import numpy as np
from .machine import DESIGNS
from . import home_motion as motion


class Envelope:
    """Clearance lower bound. Distance to a closed set is 1-Lipschitz."""
    def __init__(self,d):
        self.r=d.wheel_radius
        self.track=d.track
        self.L=d.link
        self.t=np.linspace(-self.L*.5,self.L*.5,731)[:,None]
        self.margin=self.L/(2*(len(self.t)-1))

    def gap(self,center,axis,side):
        if center[2]-abs(axis[2])*self.L*.5>.296:
            return .10
        points=center+self.t*axis
        r=np.hypot(points[:,0]-.16,points[:,2]-self.r)
        y=points[:,1]*side-.5*self.track
        def cylinder(offset,radius):
            return np.min(np.hypot(np.maximum(r-radius,0.),np.maximum(abs(y-offset)-.027,0.)))
        return min(cylinder(0.,self.r),cylinder(.044,.069))-.026-self.margin

    def actual(self,v,tag):
        base=v.body("base")
        axes=base.xmat.reshape(3,3)
        arm=v.geom(tag+"upper")
        return self.gap((arm.xpos-base.xpos)@axes,arm.xmat.reshape(3,3)[:,2]@axes,
                        1 if tag=="a" else -1)


def select(design,pose,offsets):
    d=DESIGNS[design]
    wheel=Envelope(d)
    candidates=[]
    for move in offsets:
        hand=motion.moved(pose,x=-move)
        q,reach=motion.project(np.array([[hand,hand]]),d)
        for j,tag in enumerate("ab"):
            z,angle=q[0,j,:2]
            side=1.-2.*j
            axis=np.array([np.cos(angle),np.sin(angle),0.])
            center=np.array([d.x0,side*d.shoulder,z])+axis*d.link*.5
            gap=wheel.gap(center,axis,side)
            # Saturate the reward, then prefer less travel and more reach reserve.
            rank=(reach[0,j]>=.01,gap>=.007,min(gap,.012)-.009*abs(move),reach[0,j],-j)
            candidates.append((rank,move,tag,gap))
    return sorted(candidates,reverse=True)
