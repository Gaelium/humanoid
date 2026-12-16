"""Upper-arm and base hold requests for pre-grasp simulation only."""
from collections import deque
from dataclasses import dataclass

import numpy as np

from . import drive_alarm
from .rolling_store import require

POLICIES = ("Original","Freeze","Settle")


@dataclass(frozen=True)
class Request:
    joints: np.ndarray
    position: float
    velocity: float
    jaws: object


class Remote:
    """One-way idealized return, then use the original delayed drive channel."""
    def __init__(self, policy, limits, lower, upper):
        require(policy in POLICIES,"Unknown response")
        self.policy = policy
        self.step = np.asarray(limits,dtype=float)/200
        self.lower,self.upper = map(np.asarray,(lower,upper))
        require(self.step.shape==self.lower.shape==self.upper.shape==(12,)
                and np.all(self.step>0.) and np.all(self.upper>self.lower),"Invalid arm bounds")
        self.alarm = self.previous = self.reference = self.changed = None
        self.closed = False

    def signal(self, tick, enc, odometer):
        require(self.alarm is None and enc.shape==(12,) and np.isfinite(enc).all()
                and np.isfinite(odometer), "Invalid or repeated alarm")
        self.alarm = tick
        self.observed = np.clip(enc,self.lower,self.upper)
        self.base = float(odometer)

    def sender(self, tick, request):
        require(request.joints.shape==(12,) and np.isfinite(request.joints).all()
                and np.isfinite([request.position,request.velocity]).all(),
                "Invalid submitted setpoint")
        if self.changed is None:
            self.closed |= any(v is not None for v in request.jaws.force)
        out = request
        if self.alarm is not None and tick>=self.alarm+5 and self.policy!="Original":
            if self.changed is None:
                require(not self.closed and self.previous is not None and tick==self.alarm+5,
                        "Only a pre-grasp approach may be interrupted")
                self.reference = self.previous
                self.changed = tick
            fixed = self.reference
            if self.policy=="Freeze":
                out = Request(fixed.joints,fixed.position,0.,fixed.jaws)
            else:
                prior = self.previous.joints
                target = np.clip(self.observed,prior-self.step,prior+self.step)
                out = Request(target,self.base,0.,fixed.jaws)
        self.previous = out
        return out


class Event:
    """Re-evaluate the fixed nine-sample detector on the trailing window only."""
    def __init__(self, step,kp,peak,kd,velocity):
        self.model = (step,kp,peak,kd,velocity)
        self.positions = deque(maxlen=9)
        self.words = deque(maxlen=9)

    def observe(self,q,u):
        self.positions.append(q.copy())
        self.words.append(u.copy())
        if len(self.positions)<9:
            return False
        _,trigger = drive_alarm.demand(np.asarray(self.positions),np.asarray(self.words),*self.model)
        return bool(trigger[-1].any())


def force_window(values,tick):
    subset = np.asarray(values[tick:tick+200])
    require(subset.shape==(200,2) and np.all(np.isfinite(subset)) and np.all(subset>=0.),
            "Missing contact samples")
    return dict(peak_N=float(subset[:,1].max()), impulse_Ns=float(subset[:,1].sum()*.005),
                contact_ms=int(5*np.count_nonzero(subset[:,0])))


def delivery(original, current, alarm, changed):
    require(original.ndim==2 and original.shape==current.shape and np.isfinite(current).all()
            and np.isfinite(original).all(),
            "Changed packet stream")
    diff = np.flatnonzero((original!=current).any(axis=1))
    if changed is None:
        require(not len(diff),"Uncommanded packet change")
        return None
    require(alarm is not None and changed==alarm+5 and len(diff) and diff[0]>=changed+4,
            "Response bypassed the delayed link or was not delivered")
    return int(5*(diff[0]-alarm))


def compare(before,after):
    require(before["alarm_ms"]==after["alarm_ms"] and after["delivery_ms"]>=45,
            "Different trigger")
    base,new = before["force"],after["force"]
    extra = sorted(set(after["events"])-set(before["events"]))
    avoided = sorted(set(before["events"])-set(after["events"]))
    # Ignore only explicit noncompletion flags. Unknown and wrist faults veto.
    task = {"park","acquire","pair","slip","lift","reorient","place","release"}
    no_new = set(extra)<=task
    return dict(new_events=extra,removed_events=avoided,
                peak_change_N=new["peak_N"]-base["peak_N"],
                impulse_change_Ns=new["impulse_Ns"]-base["impulse_Ns"],
                credit=0,
                eligible=(not {"traction","tip"}.intersection(after["events"]) and no_new
                          and new["peak_N"]<=base["peak_N"] and new["impulse_Ns"]<base["impulse_Ns"]))
