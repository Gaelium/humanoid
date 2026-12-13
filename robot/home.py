"""Run whole-machine household programs with passive loads and external scoring."""
from math import acos,atan2,cos,degrees,sin

import mujoco as mj
import numpy as np

from . import home_motion as motion,home_room,instruments
from .home_layout import DISHES,FURNITURE
from .ledger import digest
from .monitor import Monitor
from .wrist_load import on_path


def angle(error):
    return abs(degrees(atan2(sin(error),cos(error))))


def norm(x):
    return np.linalg.norm(x)


def state_hash(v):
    return digest(np.concatenate(([v.time],v.qpos,v.qvel,v.act)).astype("<f8").tobytes())


class Task:
    """Read-only scorer. Position errors refer to body origins, drift to the moving item."""
    def __init__(self,mon,d,plan,body="article",prefix="",start=0.):
        self.mon,self.d,self.plan,self.start=mon,d,plan,start
        self.k=d["item"]
        self.m,self.v=m,v=mon.m,mon.v
        self.item=v.body(body)
        self.furniture=self.k in FURNITURE
        self.object=set(map(int,np.flatnonzero(m.body_rootid[m.geom_bodyid]==m.body(body).id)))
        self.handle={m.geom(prefix+"bar").id} if self.furniture else self.object
        if self.k=="palmbrush":
            self.handle={m.geom(prefix+"grip").id}
        self.support={i for i in range(m.ngeom) if m.geom(i).name in
                      {prefix+s for s in ("surface","draining_board","basin")}}
        self.allowed={(i,j) for i in mon.pad for j in self.handle}
        self.pad=[{m.geom(tag+s+"pad").id for s in "lr"} for tag in "ab"]
        self.tcp=[v.site(t+"tcp").xpos for t in "ab"]
        self.offset=d["drive"]
        self.origin=self.item.xpos.copy()
        self.goal,self.turn=motion.destination(d)
        self.goal[0]+=self.offset
        self.joint=v.joint(prefix+"opening" if self.furniture else prefix+"object")
        self.first_arm="ab" if motion.two_hands(plan.scene) else getattr(plan,"primary","a")
        self.last_arm="b" if self.k=="handoff" else self.first_arm
        self.grip=plan.path.t[plan.names.index("Grip")]
        self.take=plan.path.t[plan.names.index("Grip")+1]
        self.release=plan.path.t[plan.names.index("Release")]
        self.share=plan.path.t[plan.names.index("Yield")] if "Yield" in plan.names else None
        self.dock=self.dock_angle=self.slip=self.lift=self.tilt=0.
        self.docked=False
        self.travel=self.overlap=self.acquire=self.clear_time=self.peak=self.carry=self.good=0.
        self.terminal_free=True
        self.frame={}
        self.retreat={}
        self.first_loss=None
        self.trace=[]
        self.stop=plan.duration
        self.wrench=np.zeros(6)
        self.final_contact=0.
        self.max_pre=0.
        self.prev_wipe=None
        self.failures={}
        self.audit=None
        if plan.c.get("load_audit"):
            self.audit=dict(before_N=0.,peak_N=0.,over_ms=0.,t_peak=None,phase=None)

    def contacts(self,pairs):
        pads=set()
        force=0.
        for j,(a,g) in enumerate(pairs):
            if a in self.mon.pad and g in self.handle:
                pads.add(a)
            if ((a in self.object and g in self.support) or
                (g in self.object and a in self.support)):
                mj.mj_contactForce(self.m,self.v,j,self.wrench)
                force+=max(0.,self.wrench[0])
        return pads,force

    def sample(self,t,dt,phase,closed,pairs):
        pads,load=self.contacts(pairs)
        if self.audit is not None and t>=.30:
            excess=max(0.,load-9.81*self.d["dims"][3])
            if t<self.grip:
                self.audit["before_N"]=max(self.audit["before_N"],excess)
            if excess>self.audit["peak_N"]:
                self.audit.update(peak_N=excess,t_peak=t,phase=phase)
            if excess>10.:
                self.audit["over_ms"]+=1000.*dt
        held="".join(tag for tag,ids in zip("ab",self.pad,strict=True) if ids<=pads)
        loc=self.item.xpos
        orient=self.item.xmat.reshape(3,3)
        tilt=degrees(acos(np.clip(orient[2,2],-1.,1.)))
        self.tilt=max(self.tilt,tilt)
        height=loc[2]-self.origin[2]
        self.lift=max(self.lift,height)
        if t<self.grip:
            self.max_pre=max(self.max_pre,norm(loc-self.origin))
        elif not self.docked:
            base=self.v.body("base")
            self.dock=norm(base.xpos[:2]-[self.offset,0.])
            self.dock_angle=angle(atan2(base.xmat[3],base.xmat[0]))
            self.docked=True
        if self.take-.12001<=t<self.take-1e-6 and all(s in held for s in self.first_arm):
            self.acquire+=dt
        if self.share is not None and self.share-.15-1e-6<=t<self.share-1e-6 and held=="ab":
            self.overlap+=dt
        drift=0.
        if self.take-1e-6<=t<self.release-1e-6:
            need=closed if phase!="Share" else "a"
            if not need:
                raise ValueError("Unscored carry")
            engaged=all(s in held for s in need)
            self.good+=dt*engaged
            self.carry+=dt
            if not engaged and self.first_loss is None:
                self.first_loss=(round(t,5),phase,held)
            for s in need:
                here=(self.tcp["ab".index(s)]-loc)@orient
                drift=max(drift,norm(here-self.frame.setdefault(s,here)))
            self.slip=max(self.slip,drift)
            if engaged and height>=.04 and not load:
                self.clear_time+=dt
            if phase=="Wipe":
                self.peak=max(self.peak,load)
                if engaged and 2.<=load<=18.:
                    if self.prev_wipe is not None:
                        self.travel+=abs(loc[0]-self.prev_wipe)
                    self.prev_wipe=loc[0]
                else:
                    self.prev_wipe=None
        if phase=="Release" and not self.retreat:
            for tag in self.last_arm:
                self.retreat[tag]=self.tcp["ab".index(tag)].copy()
        if t>=self.stop-.30001:
            self.terminal_free&=not bool(pads)
            if load>.05:
                self.final_contact+=dt
        if t+1e-7>=len(self.trace)*.25:
            self.trace.append([round(t,3),phase,held,*np.round(1000*loc,2),
                               round(1000*drift,2),round(load,2)])
        return dict(lift_mm=height*1e3,drift_mm=drift*1e3,load_N=load,opening=self.opening(),
                    wrist_Nm=max(norm(x) for x in self.mon.moments),tip_mm=self.mon.margin*1e3)

    def opening(self):
        if not self.furniture:
            return 0.
        q=self.joint.qpos[0]
        return q*1e3 if self.k=="drawer" else degrees(q)

    def result(self):
        k=self.k
        loc=self.item.xpos
        rot=self.item.xmat
        yaw=angle(atan2(rot[3],rot[0])-self.d["yaw"]-self.turn)
        tilt=degrees(acos(np.clip(rot[8],-1.,1.)))
        error=norm(loc-self.goal)
        speed=norm(self.joint.qvel[:3])
        retreat=min((norm(self.tcp["ab".index(s)]-x) for s,x in self.retreat.items()),default=0.)
        fraction=self.good/max(.001,self.carry)
        def gate(name,passed,at=None):
            if not passed:
                self.failures[name]=round(self.start+(self.stop if at is None else at),5)
        gate("park",self.docked and self.dock<=.015 and self.dock_angle<=2.,self.grip)
        gate("disturb",self.max_pre<=.008,self.grip)
        gate("acquire",self.acquire>=.108-1e-6,self.take)
        gate("pair",fraction>=.90,self.release)
        gate("slip",self.slip<=.008,self.release)
        if self.furniture:
            gate("open",self.opening()>=(120. if k=="drawer" else 24.))
        else:
            gate("lift",self.clear_time>=.05-1e-6,self.release)
            if k=="handoff":
                gate("shared",self.overlap>=.135-1e-6,self.share)
            if k in ("scrubber","palmbrush"):
                gate("work",self.travel>=.12 and self.peak<=30.,self.release)
            if k in DISHES:
                gate("reorient",yaw<=10.)
            gate("place",error<=.025)
            gate("stable",tilt<=12. and speed<=.05 and self.final_contact>=.25-1e-6)
        gate("release",self.terminal_free and retreat>=.06)
        return dict(dock_mm=self.dock*1e3,dock_deg=self.dock_angle,prior_mm=self.max_pre*1e3,
                    acquired_ms=self.acquire*1e3,carry_fraction=fraction,carry_s=self.carry,
                    full_grasp_s=self.good,first_loss=self.first_loss,overlap_ms=self.overlap*1e3,
                    rise_mm=self.lift*1e3,clear_s=self.clear_time,drift_mm=self.slip*1e3,
                    open_result=self.opening(),stroke_mm=self.travel*1e3,peak_scrub_N=self.peak,
                    tilt_deg=tilt,peak_tilt_deg=self.tilt,heading_deg=yaw,end_mm=1e3*error,
                    xyz_mm=1e3*loc,speed_m_s=speed,supported_s=self.final_contact,
                    free=self.terminal_free,retreat_mm=retreat*1e3,trace=self.trace)


def film(capture,task,t,values,phase):
    from .film import camera
    d=task.d
    focus=task.item.xpos.copy()
    focus[2]+=0. if task.furniture else .46*d["dims"][2]
    near=task.k in ("sink","rack","bin","handoff")
    distance=.68 if near else .475
    azimuth,elevation=49,-34
    if task.k=="shelf":
        elevation=-9
    if task.k in ("sink","rack"):
        azimuth,elevation=60,-62
    if task.k in ("plate","bowl"):
        distance,azimuth,elevation=.74,49,-26
    if task.k=="handoff":
        distance,azimuth,elevation=.88,76,-9
    if task.plan.c.get("sequence") and task.k=="block":
        distance,azimuth,elevation=.54,109,-56
    if task.k in ("drawer","cupboard"):
        distance,azimuth,elevation=.56,38,-10
    current=task.plan.c.get("low_return") and task.plan.c.get("short_end")=="ab"
    if current:
        # Keep the wrist drive out of the line of sight during a rim grasp.
        if task.k in ("plate","bowl"):
            distance,azimuth,elevation=.625,146,-64
            behind=d["wall"]-d["x"]
            if behind<.25:
                azimuth=126
        if task.k=="spoon":
            distance,azimuth,elevation=.38,116,-49
        if task.k=="handoff":
            distance,azimuth,elevation=.78,99,-27
    cams=[camera((d["drive"]*.65+.245,0.,.685),2.43,57,-15),
          camera(focus,distance,azimuth,elevation)]
    first=("Lift","lift_mm","mm",None)
    if task.furniture:
        first=("Opening","opening","mm" if task.k=="drawer" else "deg",None)
    if task.k in ("scrubber","palmbrush"):
        first=("Worktop load","load_N","N",18)
    values.update(phase=phase,article=task.k,stroke_mm=task.travel*1000,
                  item_x=task.item.xpos[0],item_y=task.item.xpos[1],item_z=task.item.xpos[2])
    effort=("Wrist load","wrist_Nm","Nm",None)
    if task.audit is not None:
        values["excess_N"]=max(0.,values["load_N"]-9.81*d["dims"][3])
        values["peak_excess_N"]=task.audit["peak_N"]
        effort=("Peak excess","peak_excess_N","N",10)
        if task.plan.c.get("landing"):
            first=("Z trim","z_trim_mm","mm",None)
    capture.frame(task.m,task.v,t,values,cams,[first,("Grip drift","drift_mm","mm",8),
                  effort,("Tip margin","tip_mm","mm",-30)],phase)


class Regulator:
    """Tare while carrying. Use only wrist Z readout to trim the working stroke."""
    def __init__(self,c,plan):
        from .counter import Pressure
        self.sensor=Pressure(dict(c,feedback=True,target=4.2,gain=c.get("gain",.0015)))
        i=plan.names.index("Press")
        self.press=plan.path.t[i]
        self.engage=plan.path.t[i+1]-.20
        self.end=plan.path.t[plan.names.index("Place")]
        self.tare=[]
        self.samples=[]

    def apply(self,t,phase,poses,reading):
        if self.press-.2<=t<self.press:
            self.tare.append(float(reading))
        if t<self.press or t>self.end+.80:
            return
        if not self.samples:
            self.sensor.next=self.press
            self.zero=np.mean(self.tare)
        self.sensor.sample(t,reading,self.zero,self.engage<=t<self.end)
        command=self.sensor.z*min(1.,(self.end+.80-t)/.80)
        poses[0,2]+=command
        if t-self.press+1e-6>=.10*len(self.samples):
            self.samples.append((t,reading,self.zero,self.sensor.force,command*1000.))


def solve(c,row,capture=None,*,world=None):
    if c["mode"] not in ("M","E") and not (c["mode"]=="A" and world is not None):
        raise ValueError("Home reference programs require a known scene")
    if c.get("sequence"):
        from .home_sequence import run
        return run(c,row,capture)
    if world is None:
        b,m,v,xml,plan=home_room.build(c)
    else:
        plan=motion.make(c)
        b,m,v,xml,plan=home_room.build(dict(c,room=world),plan)
    row["assets_sha256"]=digest(xml.encode())
    if not plan.check["feasible"]:
        row.update(outcome="fail",metrics={"program":plan.check},events=["reference"],
                   event_s={"reference":0.},cause="reference")
        return
    servo=instruments.loop(b,m,v,c)
    mon=Monitor(b,m,v,servo)
    task=Task(mon,c["room"] if world is None else world,plan)
    touch=None
    if world is not None:
        # Score placement in the physical world. Track docking at the requested stop.
        task.offset=c["room"]["drive"]
        if c["mode"] in ("E","A"):
            from .home_percept import ContactCheck
            touch=ContactCheck(plan)
    metrics={"program":plan.check,"initial_sha256":state_hash(v)}
    guides=mon.center_recorder(metrics)
    frames=0
    dt=b.dt
    sample=round(.005/dt)
    steps=round(plan.duration/dt)
    wrist=on_path(servo,c,steps,plan.phase)
    opened=plan.gap*.5
    pressure=Regulator(c,plan) if c.get("load_control") else None
    band=None
    if c.get("band"):
        from .work_pad import Band
        band=Band(task,dt)
    link=None
    if "feedback_ms" in c:
        from .sensor_link import Link
        if not touch or b.d.rate!=200.:
            raise ValueError("Delayed readings require instrumented motion at 200 Hz")
        link=Link(c["feedback_ms"])
    landing=None
    if c.get("landing"):
        from .landing import Landing
        landing=Landing(c,plan)
    for i in range(steps):
        t=i*dt
        if t+1e-7>=servo.next:
            phase,poses,x,vel,closed=plan.at(round(t,7))
            if pressure:
                pressure.apply(t,phase,poses,mon.forces[0][2])
            if link:
                normals=link.normals(t,mon.forces)
            if landing:
                if not link:
                    normals=[a[2] for a in mon.forces]
                if normals is not None:
                    landing.apply(t,poses,normals)
            forces=tuple(-plan.effort if s in closed else None for s in "aabb")
            servo.drive(poses,x,vel,close=instruments.Jaws(opened,force=forces))
        guides.before()
        wrist.drive.update(i)
        mj.mj_step(m,v)
        wrist.sample()
        if band and phase=="Wipe":
            band.observe()
        guides.observe(t)
        if i%sample:
            continue
        if v.time<t or not np.isfinite(v.qpos).all():
            row.update(outcome="fail",metrics={"instability_s":t},events=["solver"],
                       event_s={"solver":t},cause="simulation")
            return
        pairs=mon.sample(t,sample*dt,task.allowed)
        if touch:
            frame=link.grip(t,servo.sensor) if link else servo.sensor
            if frame is not None:
                touch.sample(t,phase,closed,frame)
        values=task.sample(t,sample*dt,phase,closed,pairs)
        if capture and t+1e-7>=frames/capture.fps:
            if landing:
                values["z_trim_mm"]=1000.*landing.offset*max(0.,min(1.,(landing.release+.60-t)/.60))
                values["unloaded_N"]=landing.force
            film(capture,task,t,values,phase)
            frames+=1
    if touch:
        metrics["touch"]=touch.report()
        if link:
            metrics["touch"].update(link.report())
    if band:
        metrics["band"]=band.audit()
    if pressure:
        metrics["load_feedback"]=pressure.samples
    metrics.update(task.result(),final_sha256=state_hash(v))
    if task.audit is not None:
        metrics["support_audit"]=task.audit
    if landing:
        metrics["landing"]=dict(tare_N=np.mean(landing.zero),samples=landing.log)
    mon.events.update(task.failures)
    if getattr(servo,"stale",False):
        mon.flag("timeout",True)
    wrist.finish(metrics,mon)
    mon.finish(row,metrics)
