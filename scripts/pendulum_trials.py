"""Registered motor ablations and an independent weak-form friction fit."""
import numpy as np
from scipy.optimize import lsq_linear

from robot.pendulum import SHA,inputs,rod
from robot.motor_data import logs
from scripts.challenges import store

FIELDS=("mass","length","kp","trajectory","arm_mass")


def windows(d,offset):
    """Weak form of J theta'' + b theta' + c = tau. Only positive motion."""
    t,q=inputs(d,True)[:,:2].T
    end=t[q.argmax()]
    inertia,weight=rod(d)
    period=.120
    u=np.linspace(0.,period,121)
    phase=2*np.pi*u/period
    w=(1.-np.cos(phase))/period
    dw=2*np.pi*np.sin(phase)/period**2
    ddw=(2*np.pi)**2*np.cos(phase)/period**3
    for start in np.arange(0.,end-period+1.e-10,.030):
        a=np.interp(start+u,t,q)
        travel=a[-1]-a[0]
        if travel<.05:
            continue
        acceleration=np.trapezoid((a-a[0]-u*travel/period)*ddw,u)
        speed=-np.trapezoid((a-a[0])*dw,u)
        gravity=-weight*np.trapezoid(np.sin(a+offset)*w,u)
        yield [acceleration,1.,speed,gravity-inertia*acceleration]


def fit(data,offset):
    rows=[row for d in data if d["trajectory"]=="lift_and_drop" and d["length"]==.1 for row in windows(d,offset)]
    A=np.array(rows)
    sol=lsq_linear(A[:,:3],A[:,3],bounds=(0.,np.inf),tol=1e-12)
    if not sol.success:
        raise RuntimeError(sol.message)
    return dict(inertia=sol.x[0],friction=sol.x[1],viscous=sol.x[2],zero=offset),len(rows),np.sqrt(np.mean(sol.fun**2))


def build(data):
    cases=[dict(log=i,**{k:d[k] for k in FIELDS}) for i,d in enumerate(data)]
    drop=[r for r in cases if r["trajectory"]=="lift_and_drop"]
    controls=[r for r in cases if not r["mass"] or (r["mass"]==.61 and r["kp"]==32)]
    assert (len(data),len(drop),len(controls))==(97,24,9)
    source=dict(model="pendulum",source=SHA)
    store("motordrop",dict(common=dict(source,task="passive"),cases=drop,
                           grid=dict(design=["light","m1","m6"],dt=[.0005,.00025])))
    store("motortrack",dict(common=dict(source,task="track"),grid=dict(design=["m1","m6"]),
                            cases=[dict(r,dt=.0005) for r in cases]+[dict(r,dt=.00025) for r in controls]))
    estimates=[]
    for name,offset in zip(("lag","zero","lead"),(-.10,0.,.10)):
        params,count,residual=fit(data,offset)
        print(name,params,count,residual)
        estimates.extend(dict(c,fit=params,design=name) for c in drop)
    store("motorfit",dict(common=dict(source,task="passive",dt=.0005),cases=estimates))


if __name__=="__main__":
    build([d for _,d in logs()])
