"""Signed PWM surrogate for a pair of wrist motors. No hardware I/O."""
from dataclasses import dataclass
import math
from xml.etree import ElementTree as ET

import numpy as np

from .rack import STALL,NO_LOAD
from .wrist_load import PEAK,ALLOW,TRAVEL,longest

COUNT=math.tau/4096.
RATE=.732*math.tau/60.
PWM=.001
RMS_A=.9
STALL_A=2.7
FLAGS=("wrist_voltage","wrist_current","wrist_encoder")


@dataclass(frozen=True)
class Clock:
    period:float
    feedback:str
    wire:str|None=None

    def ticks(self,step,rate):
        n=round(self.period/step)
        outer=round(1./(step*rate))
        if (self.feedback not in ("exact","counts") or n<1 or outer%n or
                abs(n*step-self.period)>1.e-10 or abs(outer*step*rate-1.)>1.e-9):
            raise ValueError("Wrist period must fit the integration and outer clocks")
        if self.wire is not None:
            from .bus_time import plan
            if self.period!=.005 or self.feedback!="counts":
                raise ValueError("Serial trials use the rounded 5 ms drive")
            plan(self.wire,step)
        return n


def install(xml,b):
    """Replace only the six position actuators after applying production draws."""
    doc=ET.fromstring(xml)
    motors=doc.find("actuator")
    b.wrist_tuning={}
    for tag in "ab":
        for axis,r in zip(("yaw","pitch","roll"),b.wrist_plant.ratio,strict=True):
            name=tag+axis
            node=motors.find(f"position[@name='{name}']")
            if node is None or node.get("joint")!=name:
                raise ValueError("Missing paired position loop")
            lo,hi=map(float,node.get("forcerange").split())
            if lo!=-hi or not 2.85*r-1.e-8<=hi<=3.*r+1.e-8:
                raise ValueError("Unexpected paired gear limit")
            b.wrist_tuning[name]=(float(node.attrib.pop("kp")),float(node.attrib.pop("kv")))
            gain=hi*STALL/PEAK
            node.tag="general"
            node.attrib.update(gainprm=str(gain),biastype="affine",
                               biasprm=f"0 0 {-gain*r/NO_LOAD}",
                               ctrllimited="true",ctrlrange=f"{-ALLOW} {ALLOW}",
                               forcelimited="true")
    return ET.tostring(doc,encoding="unicode")


def levels(value,increment):
    return np.rint(value/increment)*increment


def current(torque,gain):
    return STALL_A*np.abs(torque/gain)


class Drive:
    def __init__(self,observer,count):
        self.s=s=observer.s
        self.ids=observer.ids
        self.dt=observer.dt
        self.clock=s.wrist_clock
        self.every=self.clock.ticks(self.dt,s.d.rate)
        self.r=np.tile(observer.plant.ratio,s.n)
        self.home=np.tile(observer.plant.home,s.n)
        self.data=np.empty((3,count,len(self.ids)))
        self.gain=observer.gain
        self.drag=observer.bias[:,1]
        self.kp,self.kd=np.array([s.wrist_tuning[k] for k in observer.names]).T
        self.names=observer.names
        self.angle=s.q[s.wrist_index]
        self.speed=s.dof[s.wrist_index]
        self.offset=s.sensor.zero[s.wrist_index] if hasattr(s,"sensor") else np.zeros(len(self.ids))
        self.quantized=self.clock.feedback=="counts"
        self.used=0
        self.goal=None
        self.raw=None
        if (not np.array_equal(self.ids,s.wrist_ids) or
                not np.allclose(self.gain,observer.limit*STALL/PEAK) or
                not np.allclose(self.drag,-self.gain*self.r/NO_LOAD) or
                np.any(observer.bias[:,0]) or
                not np.all(s.m.actuator_ctrllimited[self.ids]) or
                not np.allclose(s.m.actuator_ctrlrange[self.ids],[-ALLOW,ALLOW])):
            raise ValueError("Inconsistent held-voltage actuators")
        self.poll=None
        if self.clock.wire is not None:
            from .bus_time import Poll
            self.poll=Poll(self)
        self.delay=self.poll.delay if self.poll else 0

    def update(self,i):
        if self.poll:
            self.poll.update(i)
        elif i%self.every==0:
            self.instant()

    def instant(self):
        s=self.s
        q=s.v.qpos[self.angle]+self.offset
        rate=s.v.qvel[self.speed]
        goal=s.wrist_target
        if self.quantized:
            goal=self.home+levels((goal-self.home)*self.r,COUNT)/self.r
            q=self.home+levels((q-self.home)*self.r,COUNT)/self.r
            rate=levels(rate*self.r,RATE)/self.r
        self.apply(goal,q,rate)

    def apply(self,goal,q,rate):
        self.goal=goal.copy()
        self.raw=(self.kp*(goal-q)-self.kd*rate-self.drag*rate)/self.gain
        cmd=levels(self.raw,PWM) if self.quantized else self.raw
        self.s.v.ctrl[self.ids]=np.clip(cmd,-ALLOW,ALLOW)
        self.used+=1

    def record(self,i):
        if self.used!=(i-self.delay)//self.every+1:
            raise ArithmeticError("Wrist clock lost an update")
        self.data[0,i]=self.s.v.ctrl[self.ids]
        self.data[1,i]=self.raw
        self.data[2,i]=self.s.wrist_target

    def finish(self,a,q,v,checks,mon):
        n=len(a)
        held,raw,goal=self.data[:,:n]
        intended=levels(raw,PWM) if self.quantized else raw
        expected=np.clip(intended,-ALLOW,ALLOW)
        if (not np.allclose(expected,held,rtol=0.,atol=1.e-11) or
                np.any(np.diff(held,axis=0)[np.arange(1,n)%self.every!=self.delay])):
            raise ArithmeticError("Incorrect PWM hold")
        if self.poll:
            checks["wrist_bus"]=self.poll.note(n)
        request=self.gain*held+self.drag*v
        amps=current(a,self.gain)
        # Count motor-shaft readings before wrapping. The encoder has one turn.
        err=np.maximum(np.abs((q+self.offset-self.home)*self.r),
                       np.abs((goal-self.home)*self.r))-TRAVEL
        norm=np.abs(intended)
        excess=norm>ALLOW+1.e-10
        def flag(key,mask):
            idx=np.flatnonzero(mask)
            if len(idx):
                t=idx[0]*self.dt
                mon.events[key]=min(t,mon.events.get(key,np.inf))
        axes={}
        for j,name in enumerate(self.names):
            hit=excess[:,j]
            rms=float(np.sqrt(np.mean(amps[:,j]**2)))
            flag("wrist_encoder",err[:,j]>1.e-8)
            flag("wrist_voltage",hit)
            if rms>RMS_A:
                mon.events["wrist_current"]=(n-1)*self.dt
            peak=np.argmax(norm[:,j])
            axes[name]=dict(scale=self.gain[j]/(1.5*self.r[j]*STALL),
                peak_pwm=np.abs(held[:,j]).max(),peak_raw=np.abs(raw[:,j]).max(),
                peak_command=norm[peak,j],peak_s=peak*self.dt,
                clipped_ms=hit.sum()*self.dt*1.e3,longest_ms=longest(hit)*self.dt*1.e3,
                peak_A=amps[:,j].max(),rms_A=rms,over_rated_ms=(amps[:,j]>RMS_A).sum()*self.dt*1.e3,
                room_rad=-np.max(err[:,j]),tracking_rad=np.max(np.abs(q[:,j]-goal[:,j])))
        both=amps.sum(axis=1)/.6
        peak=int(np.argmax(both))
        checks["wrist_pwm"]=dict(axes=axes,count=self.used,every=self.every,steps=n,
            peak_sum_A=both[peak],peak_sum_s=peak*self.dt,rms_sum_A=np.sqrt(np.mean(both**2)),
            mean_sum_A=both.mean(),amp_seconds=np.sum(both)*self.dt,
            clipping_steps=int(excess.any(axis=1).sum()))
        return request


class DemandWindow:
    """Maximum absolute voltage request since the previous frame, including this solve."""
    def __init__(self,wrist,key):
        if wrist is None or not wrist.drive or not wrist.drive.quantized or key!="apitch":
            raise ValueError("Expected observed quantized A pitch")
        self.wrist=wrist
        self.j=wrist.names.index(key)
        self.start=0
        self.clipped=0

    def read(self):
        end=self.wrist.n
        if end<=self.start:
            raise ArithmeticError("Repeated empty frame")
        values=self.wrist.drive.data[:,self.start:end,self.j]
        ask=np.abs(levels(values[1],PWM))
        i=int(np.argmax(ask))
        t=(self.start+i)*self.wrist.dt
        self.clipped+=int(np.count_nonzero(ask>ALLOW+1.e-10))
        self.start=end
        return dict(request_pct=100*ask[i],held_pct=100*abs(values[0,i]),peak_s=t,
                    clip_ms=self.wrist.dt*self.clipped*1000.)
