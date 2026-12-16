"""Simulated one-shot withdrawal on a pre-grasp interruption. No contact feedback."""
from collections import deque

import numpy as np

from . import relief
from .rolling_store import require

POLICIES = ("Stay","LiftBack","PathBack")
PROX = np.array([0,1,2,6,7,8])
CAP = np.array([.008,.04,.04])
WAIT,RAMP = 50,80
EARLY,LATE = 40,8


def bounded(policy,displacement,home,step,lower,upper):
    """Scale three coordinates together on each arm. Leave all wrist goals fixed."""
    require(policy in POLICIES and
            all(v.shape==(12,) and np.isfinite(v).all() for v in
                (displacement,home,step,lower,upper)) and
            np.all(lower[PROX]<=home[PROX]) and np.all(home[PROX]<=upper[PROX])
            and np.all(step>0.),"Invalid withdrawal inputs")
    movement = np.zeros(12)
    for axes in PROX.reshape(2,3):
        d = displacement[axes]
        if policy=="Stay":
            continue
        if policy=="LiftBack":
            d = np.array([max(d[0],0.),0.,0.])
        room = np.where(d>0,upper[axes]-home[axes],home[axes]-lower[axes])
        cap = np.minimum(np.minimum(room,CAP),12*step[axes])
        factor = np.divide(cap,np.abs(d),out=np.ones(3),where=d!=0.)
        movement[axes] = min(1.,factor.min())*d
    return movement


class Withdraw(relief.Proximal):
    def __init__(self,policy,*args):
        require(policy in POLICIES,"Unknown withdrawal")
        super().__init__("Proximal",*args)
        self.choice = policy
        self.history = deque(maxlen=EARLY+1)
        self.offset = np.zeros(12)
        self.origin = None
        self.reason = "no alarm"
        self.tick = -1

    def sender(self,tick,request):
        require(tick==self.tick+1,"Missing sender tick")
        self.tick = tick
        if self.alarm is None:
            self.history.append(request.joints.copy())
        if self.changed is not None:
            age = tick-self.changed-WAIT
            if age==0:
                if len(self.history)<EARLY+1:
                    self.reason = "short history"
                elif not np.array_equal(self.previous.joints,self.origin):
                    self.reason = "hold still moving"
                else:
                    delta = self.history[0]-self.history[-1-LATE]
                    self.offset = bounded(self.choice,delta,self.origin,self.step,self.lower,self.upper)
                    self.reason = "reversal" if self.offset.any() else "zero"
            if age>0 and self.offset.any():
                alpha = .5*(1.-np.cos(np.pi*min(age,RAMP)/RAMP))
                target = self.origin+alpha*self.offset
                self.observed[PROX] = np.clip(target[PROX],self.lower[PROX],self.upper[PROX])
        result = super().sender(tick,request)
        if tick==self.changed:
            self.origin = self.observed.copy()
            self.reason = "waiting"
        return result
