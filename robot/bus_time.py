"""Read and apply phases for the simulated serial actuators. No device or port access."""
from dataclasses import dataclass

import numpy as np

from .rack import STALL

# Byte counts from the ST instruction and return frames. All times below in microseconds.
def wire_time(n,feedback,sync=False):
    if n<1 or feedback not in (2,4):
        raise ValueError("Need one or more servos with two or four feedback bytes")
    request=(8+n if sync else 8*n)
    response=(6+feedback)*n
    write=8+3*n
    return dict(read_us=10*(request+response),write_us=10*write,total_us=10*(request+response+write))


def ticks(us,dt):
    n=round(us*1.e-6/dt)
    if us<0 or abs(n*dt-us*1.e-6)>1.e-10:
        raise ValueError("Packet timing is off the solve grid")
    return n


@dataclass(frozen=True)
class Schedule:
    slot:int
    jaw_lag:int
    shared:bool=False
    last:bool=False

    @property
    def apply(self):
        return self.slot*6+500 if self.slot else 0

    def jaw(self,tag):
        if tag not in ("a","b"):
            raise ValueError("Unknown jaw tag")
        return (250 if self.shared and tag=="b" else 0,self.jaw_lag)

    def check(self,dt):
        for us in (self.slot,self.apply,*self.jaw("a"),*self.jaw("b")):
            ticks(us,dt)
        if self.slot and (self.slot<wire_time(1,4)["read_us"] or
                          self.apply<wire_time(6,4)["total_us"] or self.apply>=5000):
            raise ValueError("Wrist packets exceed available time")
        if self.jaw_lag and (self.jaw_lag<wire_time(1+int(self.shared),2)["total_us"] or
                             self.jaw_lag>=1000):
            raise ValueError("Jaw packets exceed available time")
        if self.shared and (self.jaw_lag<500+wire_time(2,2)["write_us"] or
                            wire_time(1,2)["read_us"]>250):
            raise ValueError("Shared write conflicts with jaw feedback")
        return self


SCHEDULES={"loop":Schedule(0,0),"wrist":Schedule(250,0),"jaw":Schedule(0,500),
           "four":Schedule(250,500),"three":Schedule(250,750,True),
           "yaw_last":Schedule(250,500,last=True),"stress":Schedule(500,750)}


def plan(name,dt):
    if name=="shared_only":
        # F38k removes only the wrist slots. Keep earlier selection sets frozen.
        s=SCHEDULES["three"]
        return Schedule(0,s.jaw_lag,s.shared).check(dt)
    if name not in SCHEDULES:
        raise ValueError("Unknown bus schedule")
    return SCHEDULES[name].check(dt)


class Poll:
    """Two wrist buses run concurrently. Measurements use the actual solve at each poll."""
    def __init__(self,d):
        self.d=d
        self.plan=s=plan(d.clock.wire,d.dt)
        self.delay=ticks(s.apply,d.dt)
        self.slot=ticks(s.slot,d.dt)
        order=("roll","pitch","yaw") if s.last else ("yaw","pitch","roll")
        indices=[[d.names.index(arm+axis) for arm in ("a","b")] for axis in order]
        self.seq=[np.array(m,dtype=int) for m in indices for _ in range(2)]
        self.q=np.zeros((2,6))
        self.v=np.zeros((2,6))
        self.skew=np.zeros(6)
        self.total=0
        self.frame=None
        self.count=0
        d.raw=np.zeros(6)
        d.goal=d.s.v.qpos[d.angle].copy()
        if np.any(d.s.v.ctrl[d.ids]):
            raise ValueError("Initialize drive at zero duty")

    def update(self,i):
        from .wrist_drive import COUNT,RATE,levels
        d=self.d
        phase=i%d.every
        if not phase:
            self.frame=d.s.wrist_target.copy()
            self.count=0
        if self.slot:
            if phase<6*self.slot and phase%self.slot==0:
                k=phase//self.slot
                ids=self.seq[k]
                q=d.s.v.qpos[d.angle[ids]]+d.offset[ids]
                v=d.s.v.qvel[d.speed[ids]]
                r=d.r[ids]
                home=d.home[ids]
                self.q[k%2,ids]=home+levels((q-home)*r,COUNT)/r
                self.v[k%2,ids]=levels(v*r,RATE)/r
                self.count+=1
                self.total+=2
        if phase==self.delay:
            if self.slot:
                if self.count!=6:
                    raise ArithmeticError("Missing wrist reads before write")
                self.skew=np.maximum(self.skew,abs(self.q[0]-self.q[1])*d.r)
                q=(self.q[0]+self.q[1])*.5
                v=(self.v[0]+self.v[1])*.5
                goal=d.home+levels((self.frame-d.home)*d.r,COUNT)/d.r
                d.apply(goal,q,v)
            else:
                d.instant()

    def note(self,n):
        from .wrist_drive import COUNT
        p=self.plan
        d=self.d
        frames,part=divmod(n,d.every)
        expected=(6*frames+sum(part>i*self.slot for i in range(6)))*2 if self.slot else 0
        if self.total!=expected or d.used!=frames+int(part>self.delay):
            raise ArithmeticError("Serial phase counter mismatch")
        return dict(schedule=d.clock.wire,slot_us=p.slot,apply_us=p.apply,reads=self.total,
                    order=[d.names[j[0]][1:] for j in self.seq[::2]],
                    peak_pair_counts=dict(zip(d.names,np.rint(self.skew/COUNT).astype(int),strict=True)))


class JawPoll:
    """Store a pending duty separately from the command still driving the shaft."""
    def __init__(self,wire,dt,tag,out):
        read,apply=plan(wire,dt).jaw(tag)
        self.read=ticks(read,dt)
        self.apply=ticks(apply,dt)
        self.every=ticks(1000,dt)
        self.pending=None
        self.note=out["bus"]=dict(read_us=read,apply_us=apply,reads=0,writes=0,peak_norm=0.)

    def update(self,tick,regulator,angle):
        phase=tick%self.every
        if phase==self.read:
            if self.pending is not None:
                raise ArithmeticError("Missed previous jaw write")
            self.pending=regulator.duty(angle)
            self.note["reads"]+=1
        if phase==self.apply:
            if self.pending is None:
                raise ArithmeticError("No jaw read for this write")
            regulator.command=self.pending
            self.pending=None
            self.note["writes"]+=1
            self.note["peak_norm"]=max(self.note["peak_norm"],abs(regulator.command/STALL))
            return True
        return False
