"""Independent scalar replay of motor bench data, SI throughout.

Parameter estimates rounded from Rhoban/BAM at a3d02daa3d97c0af5736bc9f47b3209537db7141,
bam/params/feetech_sts3215_12V/{m1,m6}.json. See design/pendulum.md.
The model's extrapolated slopes are not hardware current or torque limits.
"""
# M1, M6 and the friction in Motor.dry are from BAM (https://github.com/Rhoban/bam at a3d02daa3d97c0af5736bc9f47b3209537db7141, Apache 2.0, see NOTICE). Changed by Gaelium: numbers rounded, formula written again as code of our own.
from dataclasses import dataclass,replace
from functools import lru_cache
import json
import math
from zipfile import ZipFile

import numpy as np

from .ledger import digest,hash_file
from .motor_data import PATH,SHA
from .rack import STALL


@dataclass(frozen=True)
class Motor:
    inertia:float
    friction:float
    viscous:float
    zero:float
    kt:float=0.
    resistance:float=1.
    gain:float=0.
    speed:float=0.
    delay:float=0.
    nonlinear:bool=False

    def dry(self,motor,load,v):
        if not self.nonlinear:
            return self.friction
        # M6 coefficients, dominant side selects the smaller squared opposing torque.
        speed=abs(v)/.115928079
        w=0. if speed>1.7 else math.exp(-(speed**9.98545980))
        extra=0.
        if motor*load<0.:
            extra=.0006893798*load**2 if abs(motor)>abs(load) else (
                   .0017805203*motor**2 if abs(motor)<abs(load) else 0.)
        return (self.friction+abs(.1547038432*load-2.2651e-8*motor)
                +w*(3.60736e-8+abs(.257123022*load-.1445127085*motor)+extra))


M1=Motor(.02798175147,.2,.03853392354,-.10,2.226170863,4.061801281,1.04380631,4.93984431,.004074306)
M6=Motor(.02342322580,.14906617023,.03777163739,-.10,2.261727383,4.158130587,1.073723583,
         4.91635863,.005565302,True)
LIGHT=replace(M1,inertia=2*.04*.01**2)
MODELS=dict(m1=M1,m6=M6,light=LIGHT)


@lru_cache(maxsize=1)
def verified():
    if not PATH.exists():
        raise FileNotFoundError("Fetch verified logs first with python -m robot.motor_data")
    if hash_file(PATH)!=SHA:
        raise ValueError("Motor data do not match the public archive")
    with ZipFile(PATH) as z:
        names=sorted(k for k in z.namelist() if k.endswith(".json"))
        if len(names)!=97 or len(set(names))!=97 or any(z.getinfo(k).file_size>5_000_000 for k in names):
            raise ValueError("Invalid motor log collection")
    return names


@lru_cache(maxsize=4)
def sample(index):
    name=verified()[index]
    with ZipFile(PATH) as z:
        raw=z.read(name)
    d=json.loads(raw)
    if d["motor"]!="sts3215_12v" or d["vin"]!=12.:
        raise ValueError("Unexpected hardware")
    return d,digest(raw)


def inputs(d,passive):
    rows=d["entries"]
    a=np.array([[e[k] for k in ("timestamp","position","speed","goal_position","torque_enable")] for e in rows])
    if not np.isfinite(a).all() or (np.diff(a[:,0])<=0).any():
        raise ValueError("Invalid motion samples")
    if passive:
        off=np.flatnonzero(a[:,4]==0)
        if len(off)<100 or off[-1]!=len(a)-1 or np.max(np.diff(off))>1:
            raise ValueError("No continuous disabled segment")
        a=a[off[0]:]
    a[:,0]-=a[0,0]
    return a


def rod(d):
    # Return external inertia and the gravitational moment coefficient.
    m,h,l=d["mass"],d["arm_mass"],d["length"]
    return (m+h/3)*l*l,9.81*(m+h/2)*l


def integrate(d,plant,sequence,dt):
    t,q,v,goal,enabled=sequence.T
    times=np.arange(math.ceil(t[-1]/dt)+1)*dt
    indices=np.clip(np.searchsorted(t,times[:-1]-plant.delay,side="right")-1,0,len(t)-1)
    target=goal[indices].tolist()
    power=enabled[indices].tolist()
    y=np.empty(len(times))
    dy=np.empty_like(y)
    position=initial=float(q[0])
    speed=float(v[0])
    y[0],dy[0]=position,speed
    ref=initial
    load,gravity=rod(d)
    inertia=load+plant.inertia
    if inertia<=0.:
        raise ValueError("Missing moment of inertia")
    output=plant.kt/plant.resistance
    voltage_gain=d["vin"]*output
    electric=plant.kt*output
    gain=.166*d["kp"]*plant.gain
    limit=plant.speed*dt
    decay=inertia/dt
    peak=peak_duty=outside=0.
    sumsq=0.
    for i,(reference,on) in enumerate(zip(target,power),1):
        ref+=min(limit,max(-limit,reference-ref))
        duty=min(.97,max(-.97,gain*(ref-position))) if on else 0.
        drag=electric if on else 0.
        applied=voltage_gain*duty
        effort=applied-drag*speed
        torque=-gravity*math.sin(position+plant.zero)
        friction=plant.dry(effort,torque,speed)
        # Project the momentum balance onto dry friction's admissible interval.
        # Electrical and mechanical damping use the end-of-step speed.
        flow=decay*speed+torque+applied
        speed=math.copysign(max(0.,abs(flow)-friction),flow)/(decay+drag+plant.viscous)
        position+=speed*dt
        y[i],dy[i]=position,speed
        peak=max(peak,abs(effort))
        peak_duty=max(peak_duty,abs(duty))
        outside+=dt*(abs(effort)>STALL)
        sumsq+=effort*effort
    return np.interp(t,times,y),np.interp(t,times,dy),dict(peak_Nm=peak,rms_Nm=math.sqrt(sumsq/len(target)),
            over_stall_ms=1000*outside,max_duty=peak_duty)


def metrics(d,plant,passive,dt):
    sequence=inputs(d,passive)
    t,q,v,goal,enabled=sequence.T
    y,dy,out=integrate(d,plant,sequence,dt)
    err=abs(y-q)
    travel=lambda u:float(np.max(abs(u-u[0])))
    out.update(samples=len(t),duration_s=t[-1],mae_rad=np.trapezoid(err,t)/t[-1],
               p95_rad=np.percentile(err,95),worst_rad=err.max(),worst_s=t[err.argmax()],
               early_rad=abs(np.interp(.1,t,y-q)),final_rad=err[-1],
               observed_peak_rad_s=np.max(abs(v)),predicted_peak_rad_s=np.max(abs(dy)),
               observed_rad=travel(q),predicted_rad=travel(y),J=plant.inertia,
               external_J=rod(d)[0],tip_Nm=rod(d)[1],dry_Nm=plant.friction,zero_rad=plant.zero,
               actual_drop=travel(q)>.10,modeled_drop=travel(y)>.10)
    events=[]
    if out["mae_rad"]>.05:
        events.append("angle")
    if passive:
        if out["early_rad"]>.05:
            events.append("early")
        if out["actual_drop"]!=out["modeled_drop"]:
            events.append("breakaway")
    else:
        if out["p95_rad"]>.10:
            events.append("p95")
        if abs(out["observed_peak_rad_s"]-out["predicted_peak_rad_s"])>.5:
            events.append("speed")
    return out,events


def solve(c,row,capture=None):
    if capture:
        raise ValueError("No footage or raw encoder data exported")
    d,sha=sample(c["log"])
    for field in ("mass","length","trajectory","kp","arm_mass"):
        if c[field]!=d[field]:
            raise ValueError("Log metadata differ")
    if c["source"]!=SHA:
        raise ValueError("Wrong motor archive")
    passive=c["task"]=="passive"
    if "fit" in c:
        if not passive:
            raise ValueError("Unpowered data only")
        plant=Motor(**c["fit"])
    else:
        plant=MODELS[c["design"]]
    out,events=metrics(d,plant,passive,c["dt"])
    row.update(assets_sha256=sha,events=events,metrics=out,cause="simulation" if events else "none",
               outcome="fail" if events else "pass")
