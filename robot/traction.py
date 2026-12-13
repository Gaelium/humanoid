"""Symplectic integration of external tractions, tilt, weight and table contact."""
import time
from typing import Any
import warp as wp
from . import reduction
import numpy as np
from . import textile as t,metrology as met
from .ledger import digest,canonical
from .constitutive import ramp_slide
from .shell import Shell,Operator
from .weave import device,timing


@wp.func
def friction(normal:wp.vec3,relative:wp.vec3,indent:float,mass:float,kn:float,
             zeta:float,mu:float,dt:float,previous:wp.vec3):
    # A shear spring with a return to the Coulomb disk. History vanishes on separation.
    v=wp.dot(normal,relative)
    rate=relative-v*normal
    load=wp.max(0.,kn*indent-2.*zeta*wp.sqrt(kn*mass)*v)
    kt=kn*.5
    drag=2.*zeta*wp.sqrt(kt*mass)*rate
    xi=previous-normal*wp.dot(previous,normal)+dt*rate
    shear=kt*xi+drag
    bound=mu*load
    if wp.length(shear)>bound:
        shear=wp.normalize(shear)*bound
        # Do not store the dynamic damping term as a residual spring on reversal.
        xi=wp.normalize(xi)*wp.min(wp.length(xi),bound/kt)
    return load*normal-shear,xi


@wp.kernel
def planar(clock:wp.array(dtype=int),dt:float,ramp:float,angle:float,g:float,
           x:wp.array(dtype=wp.vec3d),v:wp.array(dtype=wp.vec3),mass:wp.array(dtype=float),
           load:wp.array(dtype=wp.vec3),force:wp.array(dtype=Any),mat:wp.array(dtype=wp.vec3),stiffness:float,
           radius:float,kn_m:float,zeta:float,mu:float,slip:wp.array(dtype=wp.vec3),result:wp.array(dtype=float),fault:wp.array(dtype=float)):
    i=wp.tid()
    a=wp.min(1.,float(clock[0]+1)*dt/ramp)
    alpha=angle*a
    weight=mass[i]*g*wp.vec3(wp.sin(alpha),0.,-wp.cos(alpha))
    f=reduction.read(force,i)+weight+a*a*(3.-2.*a)*load[i]
    if radius>0.:
        height=radius
        k=kn_m
        if mat.shape[0]>1:
            height=mat[i][0]
            k=stiffness/mat[i][1]
        d=height-float(x[i][2])
        if d>0.:
            touch,history=friction(wp.vec3(0.,0.,1.),v[i],d,mass[i],k*mass[i],zeta,mu,dt,slip[i])
            f+=touch
            slip[i]=history
            wp.atomic_max(result,0,d)
            if mat.shape[0]>1:
                wp.atomic_max(result,2,d-height)
            wp.atomic_max(result,1,wp.length(touch))
        else:
            slip[i]=wp.vec3()
    reduction.clear(force,i)
    reduction.add(force,i,f,fault)


class Load(Operator):
    def __init__(self,c,sheet):
        self.c=c
        self.angle=float(np.deg2rad(c.get("tilt_deg",0.)))
        self.weights=sheet.mass_fraction
        forces=np.zeros_like(sheet.vertices)
        if c["task"]=="pull":
            self.weights,axis,self.span=met.clamp(sheet.vertices,c["direction"],c["width"])
            forces=c["load"]*self.weights[:,None]*axis
        self.load=wp.array(forces,dtype=wp.vec3)
        self.slip=wp.zeros_like(self.load)
        self.high=wp.zeros(3,dtype=float)

    def reset(self,shell):
        self.slip.zero_()
        self.high.zero_()

    def before(self,s,i):
        c=self.c
        wp.launch(planar,len(self.load),inputs=[s.clock,s.dt,c["ramp_s"],self.angle,
             0. if c["task"]=="pull" else 9.81,s.x,s.v,s.mass,self.load,s.force,s.material,c["stiffness"],
             c["radius"] if c["task"] in ("tilt","pinch") else 0.,c["stiffness"]/c["density"],
             c["damping"],c["friction"],self.slip,self.high,s.high])

    def score(self,s,m,events):
        hi=self.high.numpy()
        m.update(peak_point_N=hi[1],plane_indent_mm=1000*hi[0])
        if hi[0]>self.c["radius"]+.0005 or hi[2]>.0005:
            events.append("support_penetration")
        if self.c["task"]=="tilt" and not hi[1]:
            events.append("no_contact")


def readout(c,w,load,history,center,m,events):
    t,xx,yy,zz=history.T
    cm=w.sheet.mass_fraction
    mass=w.mass.numpy().sum(dtype=float)
    expected=w.sheet.area*c["density"]
    if abs(mass-expected)>1.e-6*expected:
        events.append("mass")
    m.update(com_mm=1000*np.max(np.linalg.norm(center-center[0],axis=1)),
             kinetic_mJ=500*mass*cm@(w.v.numpy()**2).sum(axis=1))
    material=[]
    if c["task"]=="pull":
        series=np.linalg.norm(history[:,1:],axis=1)/load.span-1
        tail=series[t>=t[-1]-.20]
        error=abs(tail.mean()-c["target"])
        m.update(span_mm=1000*load.span,strain_mean=tail.mean(),strain_span=np.ptp(tail),error=error)
        if m["com_mm"]>.50:
            events.append("drift")
        if c["width"] is None:
            k=int(c["direction"]=="long")
            theory=c["load"]/c["size"][1-k]/c.get("weft" if k else "modulus",c["modulus"])
            relative=abs(tail.mean()/theory-1.)
            m.update(theory=theory,relative=relative)
            if relative>.05:
                events.append("theory")
        if error>.002:
            material.append("extension")
        if np.ptp(tail)>.0005 or m["end_speed95_m_s"]>.02:
            events.append("unsteady")
    elif c["task"]=="tilt":
        series=xx-xx[0]
        onset=met.sliding_window(t,series,c["ramp_s"],load.angle)
        m.update(**onset)
        if onset["apparent_mu"] is None or abs(onset["apparent_mu"]-c["target"])>.05:
            material.append("slip_angle")
        if onset["apparent_mu"] is None or abs(onset["apparent_mu"]-c["friction"])>.05:
            events.append("friction")
        exact=ramp_slide(t,load.angle/c["ramp_s"],c["friction"])
        model=met.sliding_window(t,exact,c["ramp_s"],load.angle)
        error=abs(series-exact).max()*1000
        m.update(expected_mu=model["apparent_mu"],travel_error_mm=error)
        if error>.5:
            events.append("travel")
        pre=t<=c["ramp_s"]*np.arctan(c["target"]*.8)/load.angle
        m.update(creep_mm=abs(series[pre]).max()*1000)
        if m["creep_mm"]>3.:
            events.append("creep")
    elif c["task"]=="gravity":
        series=(zz-zz[0]+4.905*t*t)*1000
        m.update(ballistic_mm=abs(series).max())
        if m["ballistic_mm"]>.10:
            events.append("fall")
    else:
        raise ValueError(c["task"])
    m.update(numerical_pass=not events,material_events=material,trace=np.column_stack([t,series])[::max(1,len(t)//50)])
    events.extend(material)


def solve(c,row,capture=None):
    if c["task"]=="layer":
        from .layer_test import solve as two_layers
        return two_layers(c,row,capture)
    if c["task"] not in ("gravity","pull","tilt"):
        raise ValueError("Unknown material test")
    sheet=t.rectangle(c["mesh"],c["size"],c.get("diagonal","alternate"))
    x0=sheet.vertices+np.array([-.5*c["size"][0],-.5*c["size"][1],c["radius"]+c.get("drop",.00035)])
    geometry=[sheet.hash(),x0[0].tolist(),c.get("width"),c.get("direction")]
    row["assets_sha256"]=digest(canonical(geometry).encode())
    group=round(.01/c["dt"])
    steps=round(c["duration"]/c["dt"])
    if steps%group or abs(group*c["dt"]-.01)>1e-7:
        raise ValueError("Sample grid mismatch")
    setup=time.perf_counter()
    with device(c,640+len(x0)//5) as meter:
        load=Load(c,sheet)
        world=Shell(c,sheet,x0)
        # Repeat a short graph to bound graph size independently of mesh pitch.
        reps=max(1,group//60)
        if group%reps:
            raise ValueError("Use a step count divisible by 60")
        world.prepare(group//reps,[load])
        perf=dict(setup_s=time.perf_counter()-setup)
        trace=[[0.,*(load.weights@x0)]]
        center=[sheet.mass_fraction@x0]
        with timing(meter,perf):
            for j in range(steps//group):
                for i in range(reps):
                    world.tick()
                current=world.positions()
                center.append(sheet.mass_fraction@current)
                trace.append([(j+1)*group*world.dt,*(load.weights@current)])
                if (j+1)%5==0:
                    if meter:
                        meter.check()
                    if world.high.numpy()[5]:
                        break
        m,events=world.scores()
        count=world.clock.numpy()[0]
        perf.update(steps_s=count/perf["wall_s"],sim_s_per_s=count*world.dt/perf["wall_s"])
        if count!=steps:
            events.append("clock")
        if "solver" not in events:
            readout(c,world,load,np.array(trace),np.array(center),m,events)
        row.update(metrics=m,performance=perf,events=events,outcome="fail" if events else "pass",
                   cause="simulation" if events else "none")
