"""Unconstrained force, inclined plane and circular support tests on Newton VBD."""
import time
import numpy as np
import warp as wp
from .ledger import digest,canonical
from . import textile as t,metrology as met
from .weave import World,device,timing
from .motion_test import advance_time


@wp.kernel
def apply_load(clock:wp.array(dtype=int),dt:float,ramp:float,
               tractions:wp.array(dtype=wp.vec3),mass:wp.array(dtype=float),angle:float,
               force:wp.array(dtype=wp.vec3)):
    i=wp.tid()
    u=wp.min(1.0,float(clock[0]+1)*dt/ramp)
    s=u*u*(3.0-2.0*u)
    # Fixed table in an accelerating gravity direction. The tilt is quasi-static.
    alpha=angle*u
    g=mass[i]*9.81*wp.vec3(wp.sin(alpha),0.0,1.0-wp.cos(alpha))
    force[i]=force[i]+s*tractions[i]+g


@wp.kernel
def cylinder(x:wp.array(dtype=wp.vec3),r:float,total:wp.array(dtype=int),bound:int,high:wp.array(dtype=float)):
    i=wp.tid()
    p=x[i]
    d=wp.vec2(wp.length(wp.vec2(p[0],p[1]))-r,wp.abs(p[2]+0.006)-0.006)
    s=wp.length(wp.max(d,wp.vec2(0.0)))+wp.min(wp.max(d[0],d[1]),0.0)
    wp.atomic_min(high,8,s)
    if i==0:
        wp.atomic_max(high,9,float(total[0]))
        if total[0]>bound:
            wp.atomic_max(high,3,1.0)


class Fixture:
    def __init__(self,c,sheet):
        self.c=c
        self.half=c.get("plate_ratio",0.)*c["size"][0]*.5
        self.clock=wp.zeros(1,dtype=int)
        self.angle=float(np.deg2rad(c.get("tilt_deg",0.)))
        self.weights=sheet.mass_fraction
        forces=np.zeros_like(sheet.vertices)
        if c["task"]=="pull":
            self.weights,axis,self.span=met.clamp(sheet.vertices,c["direction"],c["width"])
            forces=c["load"]*self.weights[:,None]*axis
        self.tractions=wp.array(forces,dtype=wp.vec3)

    def build(self,b):
        if self.half:
            b.add_shape_cylinder(-1,radius=self.half,half_height=.006,
                xform=wp.transform(wp.vec3(0.,0.,-.006),wp.quat_identity()))

    def reset(self,w):
        self.clock.zero_()

    def before(self,w,a,b):
        wp.launch(apply_load,len(self.tractions),inputs=[self.clock,w.dt,self.c["ramp_s"],self.tractions,
                                                       w.m.particle_mass,self.angle,a.particle_f])

    def after(self,w,a,b):
        if self.half:
            ct=w.solver.contacts
            wp.launch(cylinder,len(self.tractions),inputs=[b.particle_q,self.half,ct.soft_contact_count,
                                                         ct.soft_contact_max,w.high])
        wp.launch(advance_time,1,inputs=[self.clock])


def score(c,w,fix,x,trace,m,events):
    t,xx,yy,zz=trace.T
    if c["task"]=="pull":
        series=np.linalg.norm(trace[:,1:],axis=1)/fix.span-1
        tail=series[t>=t[-1]-.20]
        error=abs(tail.mean()-c["target"])
        m.update(span_mm=fix.span*1000,strain_mean=tail.mean(),strain_span=np.ptp(tail),error=error)
        if error>.002:
            events.append("extension")
        if np.ptp(tail)>.0005 or m["end_speed95_m_s"]>.02:
            events.append("unsteady")
    elif c["task"]=="tilt":
        series=xx
        onset=met.sliding_window(t,series,c["ramp_s"],fix.angle)
        m.update(**onset)
        if onset["apparent_mu"] is None or abs(onset["apparent_mu"]-c["target"])>.05:
            events.append("slip_angle")
        pre=t<=c["ramp_s"]*np.arctan(c["target"]*.8)/fix.angle
        m.update(creep_mm=abs(series[pre]).max()*1000)
        if m["creep_mm"]>3.:
            events.append("creep")
    else:
        series=zz
        m.update(**met.drape(x,w.sheet,fix.half),drop_mm=-1000*min(x[:,2]),
                 support_mm=float(w.high.numpy()[8])*1000,center_mm=1000*np.linalg.norm([xx[-1],yy[-1]]))
        if m["end_speed95_m_s"]>.05 or m["center_mm"]>5.:
            events.append("unsteady")
        if abs(m["drape"]-c["target"])>.05:
            events.append("shadow")
        if m["raster_error"]>.01:
            events.append("resolution")
    if c["task"]!="pull" and not m["support_pairs"]:
        events.append("no_contact")
    m.update(trace=np.column_stack((t,series))[::max(1,len(t)//50)])


def solve(c,row,capture=None):
    sheet=t.rectangle(c["mesh"],c["size"],c.get("diagonal","alternate"))
    x0=sheet.vertices+np.array([-.5*c["size"][0],-.5*c["size"][1],c["radius"]+c.get("drop",.00035)])
    if c["task"] not in ("tilt","pull","drape") or (c["task"]=="pull")!=bool(c.get("gravity")==[0.,0.,0.]):
        raise ValueError("Invalid fixture or gravity")
    boxes=[(0.,0.,-.02,3.,.45,.02)] if c["task"]=="tilt" else ()
    geometry=[sheet.hash(),x0[0].tolist(),boxes,c.get("plate_ratio"),c.get("width"),c.get("direction")]
    row["assets_sha256"]=digest(canonical(geometry).encode())
    group=c["group"]
    steps=round(c["duration"]/c["dt"])
    if steps%group or abs(steps*c["dt"]-c["duration"])>1e-7:
        raise ValueError("Sample grid mismatch")
    setup=time.perf_counter()
    with device(c,620+len(x0)//6) as meter:
        fix=Fixture(c,sheet)
        world=World(c,sheet,x0,boxes=boxes,moving=fix)
        world.prepare(group)
        perf=dict(setup_s=time.perf_counter()-setup)
        trace=[[0.,*list(fix.weights@x0)]]
        with timing(meter,perf):
            for i in range(steps//group):
                world.tick()
                trace.append([(i+1)*group*c["dt"],*list(fix.weights@world.positions())])
                if meter and (i+1)%10==0:
                    meter.check()
        perf.update(steps_s=steps/perf["wall_s"],sim_s_per_s=steps*c["dt"]/perf["wall_s"])
        m,events=world.scores()
        if fix.clock.numpy()[0]!=steps:
            events.append("clock")
        if "solver" not in events:
            score(c,world,fix,world.positions(),np.asarray(trace),m,events)
        row.update(metrics=m,performance=perf,events=events,
                   outcome="fail" if events else "pass",cause="simulation" if events else "none")
