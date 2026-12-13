"""Two-way finite-arm shell pickup. World geometry from the ordinary G3b benchmark."""
import time
import mujoco as mj
import numpy as np

from . import laundry_room as room,coupled_room as model,laundry_contact as trial
from . import home,instruments
from .coupling import Exchange
from .ledger import digest,canonical
from .monitor import Monitor
from .wrist_load import on_path
from .self_touch import SelfTouch
from .shell import Shell
from .traction import Load
from .weave import device,timing


class Witness(trial.Pickup):
    def __init__(self,mon,z,p,g,x,origin,hand,facets=None):
        super().__init__(mon,z,p,facets if facets is not None else [g],x+origin)
        self.hand=hand
        self.allowed=set()
        self.origin=origin
        self.forces=np.zeros((2,len(hand.normal)))
        self.outside=False
        if z.get("half_fold"):
            from .towel_turn import Record
            self.turn=Record(self)

    def loads(self,pairs):
        self.forces[0]=self.hand.normal
        if len(self.facets)>1:
            self.forces[1]=self.hand.other
            self.peak_other=max(self.peak_other,self.forces[1].max())
        self.high_force=max(self.high_force,self.hand.normal.max())
        return self.forces

    def update(self,s,t,phase,pairs,active):
        if active:
            self.x[:]=s.positions()+self.origin
            self.strain=max(self.strain,np.max(np.abs(s.sheet.strain(self.x))))
            d=self.z["room"]
            lower=d["drive"]+(.245 if d["item"]=="sock" else d["front"])
            upper=d["drive"]+d["wall"]
            self.outside|=bool(self.x[:,0].min()<lower or self.x[:,0].max()>upper
                               or abs(self.x[:,1]).max()>.5*d["aisle"])
        sample=self.sample(t,phase,pairs)
        if hasattr(self,"turn"):
            self.turn.sample(self,t,phase)
        return sample


def parameters(c,piece,g):
    sub=c["substeps"]
    dt=c.get("dt",.00025)
    if sub%c["refit"] or abs(sub/dt-round(sub/dt))>1.e-6:
        raise ValueError("Need exact cloth steps per rigid exchange and per search refresh")
    config=dict(c,task="pinch",dt=dt/sub,radius=.5*piece.thickness,
                density=float(piece.mass/g.area),ramp_s=.01)
    if isinstance(piece,model.Stack):
        config.update(strata=piece.strata)
    return config


def run(c,z,p,info,piece,g,x,origin,meter,row,capture=None,facets=None):
    start=time.perf_counter()
    b,m,v,xml=model.rigid(z,p)
    arm=model.Interface(m,v,z,origin)
    arm.measure()
    config=parameters(c,piece,g)
    s=Shell(config,g,x)
    hand=Exchange(config,s,arm)
    s.prepare(c["substeps"],[Load(config,g),SelfTouch(config,s),hand])
    row["assets_sha256"]=digest(canonical([digest(xml.encode()),g.hash(),piece.__dict__,
                                            config,arm.keys,arm.profile.tolist()]).encode())
    servo=instruments.loop(b,m,v,z)
    mon=Monitor(b,m,v,servo)
    task=Witness(mon,z,p,g,x,origin,hand,facets)
    metrics=dict(initial_sha256=home.state_hash(v))
    guides=mon.center_recorder(metrics)
    dt=b.dt
    sample=round(.005/dt)
    steps=round(p.duration/dt)
    wrist=on_path(servo,z,steps,p.phase)
    activate=max(0,int((p.path.t[p.names.index("Descend")]-.16)/dt))
    start_clearance=100.
    perf=dict(setup_s=time.perf_counter()-start)
    frames=0
    if capture:
        from .coupled_film import Gallery
        gallery=Gallery(capture,s,task)
        perf["renderer"]=capture.renderer
    clock=0
    peak=[]
    progress=None
    if c.get("checkpoints") and not capture and not row["batch"].startswith("replay-"):
        from .shell_resume import Progress
        progress=Progress(row,activate,steps,arm)
        perf["checkpoint"]=progress.report()

    with timing(meter,perf):
        for i in range(steps):
            t=i*dt
            if t+1e-7>=servo.next:
                phase,poses,base,vel,closed=p.at(round(t,7))
                forces=tuple(-p.effort if tag in closed else None for tag in "aabb")
                servo.drive(poses,base,vel,close=instruments.Jaws(.5*p.gap,force=forces))
            guides.before()
            wrist.drive.update(i)
            active=i>=activate
            if active:
                # Complete the position/velocity stages before observing the sliding
                # fingers. Average shell reactions across the current rigid step.
                mj.mj_step1(m,v)
                if not (progress.step(i,s,hand) if progress else hand.step(s)):
                    break
                mj.mj_step2(m,v)
                arm.release()
                clock+=c["substeps"]
            else:
                mj.mj_step(m,v)
            wrist.sample()
            guides.observe(t)
            if i%sample:
                continue
            if v.time<t or not np.isfinite(v.qpos).all() or any(v.warning.number):
                break
            if not active:
                a=arm.measure()
                dz=a[:,0,2]-np.abs(a[:,1:4,2])@np.array([.008,.052,.029])
                start_clearance=min(start_clearance,np.min(dz)-(piece.thickness+piece.height)-.00035)
            elif s.high.numpy()[5]:
                break
            pairs=mon.sample(t,sample*dt,task.allowed)
            if progress and progress.again(i):
                progress.recover(i,s,task,peak)
                if meter and i%(10*sample)==0:
                    meter.check()
                continue
            values=task.update(s,t,phase,pairs,active)
            if capture and t+1.e-7>=frames/capture.fps:
                gallery.show(t,phase,values)
                frames+=1
            if active and i%(10*sample)==0:
                peak.append([round(t,5),phase,*np.round(hand.normal,4),
                             *np.round(servo.gap()*1000.,4),round(task.peak*1000.,3)])
                if facets is not None:
                    peak[-1].extend(np.round(hand.other,4))
            if progress and active and i%(50*sample)==0:
                progress.save(i,s,task,peak)
            if meter and i%(10*sample)==0:
                meter.check()
    measured=int(s.clock.numpy()[0])
    rewound=progress.rewind if progress else 0
    perf.update(steps_s=(measured-rewound*c["substeps"])/perf["wall_s"],
                sim_s_per_s=(v.time-rewound*dt)/perf["wall_s"])
    shell,faults=s.scores()
    record=dict(**info,shell=shell,mesh_sha256=g.hash(),area_m2=g.area,density=config["density"],
                rigid_s=dt,shell_s=config["dt"],steps=measured,activation_s=activate*dt,
                airborne_min_mm=start_clearance*1000.,jaw_trace=peak)
    if facets is not None:
        record.update(layers=piece.layers,strata=piece.strata,
                      sheet_sha256=[a.hash() for a in facets])
    if measured!=clock or clock!=(steps-activate)*c["substeps"]:
        row.update(outcome="fail",metrics=dict(**record,instability_s=t),events=["solver","clock",*faults],
                   event_s={k:t for k in ("solver","clock",*faults)},cause="simulation",performance=perf)
        return
    if start_clearance<.005:
        faults.append("activation")
    if task.outside:
        faults.append("outside_model")
    if getattr(servo,"stale",False):
        mon.flag("timeout",True)
    task.indent=max(shell.get("jaw_indent_mm",0.),shell.get("plane_indent_mm",0.))*.001
    extra=task.finish()
    if hasattr(task,"turn"):
        extra["fold"]=task.turn.finish(task,extra)
    metrics.update(final_sha256=home.state_hash(v))
    wrist.finish(metrics,mon)
    for name in faults:
        mon.flag(name,True)
    mon.finish(row,metrics)
    row["metrics"]={**record,**extra,**{k:v for k,v in row["metrics"].items() if k in trial.KEEP}}
    row["performance"]=perf
    if faults or set(row["events"])&{"strain","penetration"}:
        row["cause"]="simulation"


def solve(c,row,capture=None):
    if c["task"] not in ("sock","towel","pile") or c.get("cell")!="nominal":
        raise ValueError("The coupled experiment needs an uninterrupted nominal support")
    z,p,info=room.prepare(c)
    if not info["executed"]:
        events=info["stops"][-1]["flags"]
        row.update(assets_sha256=digest(canonical(z).encode()),metrics=info,cause="reference",
                   outcome="fail",events=events,event_s={k:0. for k in events})
        return
    facets=None
    if c["task"]=="pile":
        piece,g,x,origin,facets=model.pile(z,c["focus_mm"])
    else:
        piece,g,x,origin=model.textile(z,c["focus_mm"])
    estimate=1070+len(x)//4
    with device(c,estimate+(380 if capture else 0)) as meter:
        run(c,z,p,info,piece,g,x,origin,meter,row,capture,facets)
