"""Paired wrist inertia hypotheses and integration-rate effort and DC envelope checks."""
from dataclasses import dataclass
import numpy as np

from .rack import NO_LOAD,RATED,STALL

RATIOS=np.array([1.,5./3.,1.])
EFFICIENCY=.90
PEAK=2.
ALLOW=.79
TOL=1.e-8
AUDIT_FLAGS=("wrist_clamp","wrist_equal","wrist_split")


@dataclass(frozen=True)
class Plant:
    model:str
    losses:bool

    def __post_init__(self):
        if self.model not in ("m1","m6") or type(self.losses) is not bool:
            raise ValueError("Expected fitted wrist plant and explicit loss flag")

    def passive(self,index,original):
        from .pendulum import MODELS
        p=MODELS[self.model]
        r=RATIOS[index]
        inertia=2*p.inertia*r*r
        if not self.losses:
            return inertia,original,0.
        return inertia,2*r*p.friction,2*r*r*p.viscous


def longest(mask):
    steps=np.diff(np.r_[0,np.asarray(mask,dtype=np.int8),0])
    return int((np.flatnonzero(steps<0)-np.flatnonzero(steps>0)).max(initial=0))


def flow(torque,speed,ratio,share,dt):
    """One servo in the geared pair. Positive power drives the joint."""
    w=speed*ratio
    u=torque*(share/(ratio*EFFICIENCY))
    fraction=np.abs(u/STALL+w/NO_LOAD)
    work=w*u
    rms=np.sqrt(u@u/len(u))
    bad=(fraction>ALLOW)|(np.abs(u)>PEAK)|(np.abs(w)>NO_LOAD)
    indices=np.flatnonzero(bad)
    j=int(fraction.argmax())
    peak=int(np.argmax(np.abs(u)))
    p=dict(share=share,rms_Nm=rms,peak_Nm=abs(u[peak]),peak_s=peak*dt,
           shaft_rad_s=np.abs(w).max(),duty=fraction[j],at_s=j*dt,
           torque_at_Nm=u[j],speed_at_rad_s=w[j],motoring=bool(work[j]>0.),
           positive_J=dt*np.maximum(work,0.).sum(),negative_J=dt*np.minimum(work,0.).sum(),
           over_full_ms=1000*dt*(fraction>1.).sum(),over_duty_ms=1000*dt*(fraction>ALLOW).sum(),
           over_torque_ms=1000*dt*(np.abs(u)>PEAK).sum(),over_speed_ms=1000*dt*(np.abs(w)>NO_LOAD).sum(),
           adverse_ms=1000*dt*len(indices),continuous_ms=1000*dt*longest(bad),
           first_s=float(indices[0]*dt) if len(indices) else ((len(u)-1)*dt if rms>RATED else None))
    return p


def events(axes):
    flags={}
    for key,a in axes.items():
        if a["first_s"] is not None:
            flags["wrist_clamp"]=min(flags.get("wrist_clamp",np.inf),a["first_s"])
        for i,name in enumerate(("equal","split"),1):
            values=[a[k][name]["first_s"] for k in ("applied","demand")]
            found=[t for t in values if t is not None]
            if found:
                tag=AUDIT_FLAGS[i]
                flags[tag]=min(flags.get(tag,np.inf),*found)
    return flags


def axis(torque,request,speed,limit,ratio,dt,phase):
    if len(request)<1 or not all(np.isfinite(a).all() for a in (torque,request,speed)):
        raise ArithmeticError("Invalid wrist sample")
    residual=np.abs(np.clip(request,-limit,limit)-torque).max()
    if residual>TOL:
        raise ArithmeticError(f"Wrist drive reconstruction disagrees by {residual} N m")
    excess=np.maximum(np.abs(request)-limit,0.)
    hit=excess>TOL
    times=np.flatnonzero(hit)
    worst=int(np.argmax(np.abs(request)))
    out=dict(limit_Nm=limit,ratio=ratio,count=len(request),
             requested_Nm=abs(request[worst]),applied_Nm=np.abs(torque).max(),
             excess_Nm=excess[worst],reconstruction_Nm=residual,
             peak_s=worst*dt,peak_phase=phase(worst*dt),
             first_s=times[0]*dt if len(times) else None,
             first_phase=phase(times[0]*dt) if len(times) else None,
             clipped_ms=1000*dt*len(times),longest_ms=1000*dt*longest(hit))
    for name,values in (("applied",torque),("demand",request)):
        out[name]={key:flow(values,speed,ratio,share,dt) for key,share in (("equal",.5),("split",.6))}
    return out


def windows(request,torque,speed,axes,names,dt):
    names=list(names)
    worst=max(names,key=lambda name:axes[name]["requested_Nm"]/axes[name]["limit_Nm"])
    first=min((k for k in names if axes[k]["first_s"] is not None),
              default=None,key=lambda name:axes[name]["first_s"])
    pairs=[("peak",worst,"peak_s")]
    if first:
        pairs.append(("first",first,"first_s"))
    output={}
    width=round(.005/dt)
    for k,name,index in pairs:
        j=round(axes[name][index]/dt)
        a=names.index(name)
        region=slice(max(0,j-width),min(len(request),j+width+1))
        output[k]=dict(axis=name,index=j,begin=region.start,
            values=np.stack([request[region,a],torque[region,a],speed[region,a]],axis=1))
    return output


class Observer:
    def __init__(self,servo,station,count):
        self.s=servo
        self.station=station
        m=servo.m
        ids=servo.ids.reshape(-1,6)[:,3:].ravel()
        self.ids=ids
        self.names=[m.actuator(i).name for i in ids]
        self.dt=m.opt.timestep
        if (len(ids)!=6 or not np.all(m.actuator_gainprm[ids,0]>0.)
                or np.any(m.actuator_ctrllimited[ids]) or np.any(m.actuator_biasprm[ids,0])):
            raise ValueError("Expected two sets of position servos")
        self.gain=m.actuator_gainprm[ids,0]
        self.bias=m.actuator_biasprm[ids,1:3]
        self.limit=m.actuator_forcerange[ids,1]
        self.n=0
        self.data=np.empty((4,count,len(ids)))

    def sample(self):
        # During implicitfast the actuator length, velocity, and force fields
        # refer to the same solve, while qvel already contains the new state.
        v=self.s.v
        for j,field in enumerate((v.actuator_force,v.ctrl,v.actuator_length,v.actuator_velocity)):
            self.data[j,self.n]=field[self.ids]
        self.n+=1

    def finish(self,checks,mon):
        a,c,q,v=self.data[:,:self.n]
        request=self.gain*c+self.bias[:,0]*q+self.bias[:,1]*v
        ratios=np.tile(RATIOS,2)
        axes={}
        for j,k in enumerate(self.names):
            axes[k]=axis(a[:,j],request[:,j],v[:,j],self.limit[j],ratios[j],self.dt,self.station.phase)
            if "wrist_plant" in self.station.c:
                idx=np.flatnonzero(np.abs(request[:,j])-self.limit[j]>TOL)
                times=idx*self.dt
                parked=(times>=self.station.restore)&(times<self.station.release)
                axes[k]["park_clipped_ms"]=parked.sum()*self.dt*1000.
        checks["wrist_audit"]=dict(axes=axes,dt_us=1.e6*self.dt,steps=self.n,
            nominal_fraction=self.s.nominal_saturated/max(self.s.samples,1),
            windows=windows(request,a,v,axes,self.names,self.dt))
        for name,t in events(axes).items():
            mon.events.setdefault(name,t)


class FilmWindow:
    """Extract signed values at the largest absolute request since the last image."""
    def __init__(self,audit,key):
        if key not in ("bpitch","broll"):
            raise ValueError("No upper hand angle selected")
        self.audit=audit
        self.key=key
        self.j=audit.names.index(key)
        self.index=0
        self.clips=0

    def read(self):
        j=self.j
        a=self.audit
        u,c,q,v=a.data[:,self.index:a.n,j]
        if not len(c):
            raise ValueError("No new solves to display")
        request=a.gain[j]*c+a.bias[j,0]*q+a.bias[j,1]*v
        k=int(np.argmax(np.abs(request)))
        self.clips+=int(np.count_nonzero(np.abs(request)-a.limit[j]>TOL))
        t=(self.index+k)*a.dt
        self.index=a.n
        split=.6/(RATIOS[("yaw","pitch","roll").index(self.key[1:])]*EFFICIENCY)
        values=dict(request=abs(request[k]),applied=abs(u[k]),installed=a.limit[j],
                    signed_request=request[k],signed_effort=u[k],speed=v[k],sample_s=t,
                    demand_60=abs(request[k])*split,clipped_ms=self.clips*a.dt*1000.)
        label="B "+self.key[1:]
        fields=[(label+" request","request","N m",a.limit[j]),("Applied","applied","N m",None),
                ("60% estimate","demand_60","N m",2.),("Time clipped","clipped_ms","ms",.000001)]
        return values,fields
