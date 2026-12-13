"""Whole-body floor travel. Distinguish unloaded access from cloth pickup."""
import mujoco as mj
import numpy as np

from . import home,home_room,home_motion as motion,home_domain as domain,instruments
from .home_transfer import faults,KEEP
from .ledger import digest,canonical
from .monitor import Monitor
from .wheel_space import Envelope,select
from .machine import DESIGNS
from .wrist_load import on_path


def points(d):
    """Aim the closing axis along the long direction of the sock proxy."""
    x,y=motion.rotate(d["yaw"],[-d["dims"][0]*.5+.001,0.])
    return np.array([d["x"]+x,d["y"]+y,d["dims"][2]+.029,
                     d["yaw"],motion.DOWN,motion.DOWN])


def travel(z):
    d=z["room"]
    p=motion.Program(z)
    p.gap=.036
    p.start(motion.stowed())
    p.add("Stand by",.4)
    p.add("Approach",1.98,base=d["drive"])
    p.add("Park",.60)
    pick=points(d)
    tag=z.get("primary","a")
    p.add("Extend",2.91,{tag:motion.moved(pick,z=1.056-pick[2])})
    p.add("Lower",10.75,{tag:motion.moved(pick,z=.123)})
    p.add("Align",1.65,{tag:motion.moved(pick,z=.020)})
    p.add("Descend",.48,{tag:pick})
    p.add("Hover",.65)
    p.add("Lift",1.18,{tag:motion.moved(pick,z=.068)})
    p.add("Settle",.42)
    return p.finish()


def commands(c):
    d=domain.layout.nominal("sock") if c["cell"]=="nominal" else domain.conditions(c)
    if d["item"]!="sock" or c["mode"] not in ("M","E"):
        raise ValueError("Use an M/E floor request")
    settings=domain.program(c,d)
    settings.update(design=c["design"],neutral=True,dt=c.get("dt",.00025),low_return=c.get("low_return",False))
    log=[]
    options=[(None,step,"a",None) for step in domain.offsets(d)]
    if c.get("allocate"):
        options=select(c["design"],points(d),domain.offsets(d))
    for _,step,tag,estimated in options:
        z=dict(settings,room=domain.shift(d,step),primary=tag)
        p=travel(z)
        issues=faults(p)
        log.append(dict(mm=step*1000,flags=issues,arm=tag,predicted_mm=None if estimated is None else estimated*1000))
        if not issues:
            break
    return z,p,dict(executed=not issues,stops=log,room_sha256=digest(canonical(d).encode()),
                    time_s=p.duration,program=p.check)


def lowest(m,v,j):
    a,b,h=m.geom_size[j]
    x,y,z=abs(v.geom_xmat[j,6:])
    if m.geom_type[j]==mj.mjtGeom.mjGEOM_CYLINDER:
        return v.geom_xpos[j,2]-a*np.hypot(x,y)-b*z
    if m.geom_type[j]!=mj.mjtGeom.mjGEOM_BOX:
        raise ValueError("Unexpected pad geometry")
    return v.geom_xpos[j,2]-a*x-b*y-h*z


def chassis(m,tag):
    # Explicit distance queries include parent pairs that may lack automatic contacts.
    return [(m.geom(tag+name).id,m.geom(other).id)
            for name in ("block","upper","riser","fore","drop","yawcase","beltcase")
            for other in ("lefttire","righttire","box","cross_tie","caster")
            if any(m.geom(i).name==other for i in range(m.ngeom))]


def aligned_gap(m,v,i,j):
    """Separation of axis-aligned boxes in a common chassis frame."""
    R=v.geom_xmat[j].reshape(3,3)
    offset=R.T@(v.geom_xpos[i]-v.geom_xpos[j])
    delta=np.abs(offset)-m.geom_size[i]-m.geom_size[j]
    return np.linalg.norm(np.maximum(delta,0.))+min(0.,max(delta))


class Audit:
    def __init__(self,m,v,tag="a",wheel=None):
        self.tag,self.wheel,self.full_width=tag,wheel,.10
        self.m,self.v=m,v
        self.pairs=chassis(m,tag)
        self.gaps={}
        # Both slides translate along the local Z axis without rotation.
        self.same_frame={(i,j) for i,j in self.pairs if m.geom(i).name==tag+"block" and
                         m.geom(j).name in ("box","cross_tie")}
        self.slide=v.joint(tag+"weight").qpos
        self.return_limit=m.joint(tag+"weight").range
        self.stroke_clearance=np.inf
        self.return_peak=0.
        self.minimum=[np.inf,None,None]
        self.noses=[m.geom(tag+s+"pad").id for s in "lr"]
        # The narrow nose is a separate collision volume on the stepped hand.
        from .pad_shape import aliases
        self.noses.extend(i for i,target in aliases(m).items() if target in self.noses)
        self.lowest=1.
        self.tcp=v.site(tag+"tcp").xpos
        self.trace=[]
        self.hold=[]

    def sample(self,t,phase,goal,d):
        m,v=self.m,self.v
        if t+1.e-8>=len(self.trace)*.05:
            self.trace.append([t,*self.tcp])
        if self.wheel is not None:
            self.full_width=min(self.full_width,self.wheel.actual(v,self.tag))
        for i,j in self.pairs:
            gap=(aligned_gap(m,v,i,j) if (i,j) in self.same_frame else
                 mj.mj_geomDistance(m,v,i,j,.1,None))
            if gap<self.gaps.get((i,j),.10):
                self.gaps[i,j]=gap
                if gap<self.minimum[0]:
                    self.minimum=[gap,[m.geom(i).name,m.geom(j).name],t]
        self.return_peak=max(self.return_peak,self.slide[0])
        self.stroke_clearance=min(self.stroke_clearance,
                                  self.return_limit[1]-self.slide[0],self.slide[0]-self.return_limit[0])
        low=min(lowest(m,v,j) for j in self.noses)
        self.lowest=min(self.lowest,low)
        if phase=="Hover":
            self.hold.append([t,low,*self.tcp,np.linalg.norm(self.tcp-goal[:3]),
                              np.linalg.norm(self.tcp[:2]-goal[:2]),v.body("base").xpos[0]-d["drive"]])

    def finish(self,mon):
        gap,pair,t=self.minimum
        h=np.array(self.hold)
        last=h[h[:,0]>=h[-1,0]-.30]
        miss=np.max(last[:,5])
        dock=np.max(abs(last[:,7]))
        mon.flag("deck",gap<.005)
        mon.flag("counter_stop",self.stroke_clearance<.005)
        mon.flag("wheel_width",self.full_width<.005)
        mon.flag("plane",self.lowest<=0.)
        mon.flag("approach",miss>.002)
        mon.flag("park",dock>.015)
        return dict(hover_mm=miss*1000,xy_mm=np.max(last[:,6])*1000,dock_mm=dock*1000,
                    min_nose_mm=self.lowest*1000,hover_z_mm=np.mean(last[:,1])*1000,
                    clearance_mm=gap*1000,closest_pair=pair,closest_s=t,arm=self.tag,
                    wheel_mm=self.full_width*1000 if self.wheel is not None else None,
                    return_peak_mm=self.return_peak*1000,return_gap_mm=self.stroke_clearance*1000,
                    clearance_by_surface_mm={k:1000*min([.10]+[dist for (_,j),dist in self.gaps.items()
                                                          if self.m.geom(j).name==k])
                                            for k in ("lefttire","righttire","box","cross_tie")},
                    path_m=np.array(self.trace)[::4])


def solve(c,row,capture=None):
    z,p,info=commands(c)
    if not info["executed"]:
        row.update(assets_sha256=digest(canonical(z).encode()),metrics=info,cause="reference",
                   outcome="fail",events=faults(p),event_s={k:0. for k in faults(p)})
        return
    d=z["room"]
    b=home_room.mobile(z,p)
    b.bodies.extend((home_room.room(d),home_room.furnishing(d)))
    m,v,xml=b.create()
    row["assets_sha256"]=digest(xml.encode())
    servo=instruments.loop(b,m,v,z)
    mon=Monitor(b,m,v,servo)
    audit=Audit(m,v,z["primary"],Envelope(DESIGNS[c["design"]]) if c.get("width") else None)
    metrics=dict(initial_sha256=home.state_hash(v))
    guides=mon.center_recorder(metrics)
    dt=b.dt
    sample=round(.005/dt)
    steps=round(p.duration/dt)
    wrist=on_path(servo,z,steps,p.phase)
    for i in range(steps):
        t=i*dt
        if t+1e-7>=servo.next:
            phase,poses,x,vel,_=p.at(round(t,7))
            servo.drive(poses,x,vel,close=instruments.Jaws(.5*p.gap,force=(None,)*4))
        guides.before()
        wrist.drive.update(i)
        mj.mj_step(m,v)
        wrist.sample()
        guides.observe(t)
        if i%sample:
            continue
        if v.time<t or not np.isfinite(v.qpos).all():
            row.update(outcome="fail",metrics=dict(info,instability_s=t),events=["solver"],
                       event_s={"solver":t},cause="simulation")
            return
        mon.sample(t,sample*dt,set())
        audit.sample(t,phase,poses["ab".index(z["primary"])],d)
    if getattr(servo,"stale",False):
        mon.flag("timeout",True)
    extra=audit.finish(mon)
    metrics.update(final_sha256=home.state_hash(v))
    wrist.finish(metrics,mon)
    mon.finish(row,metrics)
    row["metrics"]={**info,**extra,**{k:v for k,v in row["metrics"].items() if k in KEEP}}
