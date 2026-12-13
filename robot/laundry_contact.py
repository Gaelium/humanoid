"""Contact-resolved attempt on the mobile robot. No pins or hand-to-cloth constraints."""
import time

import mujoco as mj
import numpy as np

from . import laundry_room as room,home,instruments
from .home_transfer import KEEP
from .ledger import canonical,digest
from .monitor import Monitor
from .wrist_load import on_path


class Pickup:
    def __init__(self,mon,z,p,sheets=None,xyz=None):
        m,v=mon.m,mon.v
        self.mon,self.p,self.z=mon,p,z
        self.external=sheets is not None
        self.x=xyz if self.external else v.flexvert_xpos
        self.ref=self.x.copy()
        self.last=self.x.copy()
        self.ends=(list(np.cumsum([0]+[len(a.vertices) for a in sheets])) if self.external
                   else list(m.flex_vertadr)+[len(self.x)])
        self.top=slice(*self.ends[-2:])
        self.patches={}
        self.servo=z["grasp"]
        self.pad=[m.geom(h+k+"pad").id for h in self.servo for k in "lr"]
        self.allowed={(i,-1) for i in self.pad}
        self.wheel=room.wheel_space.Envelope(mon.b.d)
        self.width=.1
        self.tcp=[v.site(h+"tcp").xpos for h in self.servo]
        self.facets=sheets if self.external else [piece.footprint(z["pitch"]) for piece in room.pieces(z["room"])]
        assert [len(a.vertices) for a in self.facets]==list(np.diff(self.ends))
        assert np.allclose(self.ref[self.top,2],self.ref[-1,2])
        self.at_hold=None
        self.grasp_frames=[]
        self.acquisition=[]
        self.dwell=[]
        self.slip=self.second=self.other_lift=self.other_drag=0.
        self.indent=self.strain=self.peak=self.high_force=0.
        self.iterations=self.peak_other=0
        self.end_speed=self.tail=0.
        self.trace=[]
        self.wrench=np.zeros(6)
        self.before=None
        self.take=p.path.t[p.names.index("Lift")]
        self.release=p.path.t[p.names.index("Release")]
        self.hold=p.path.t[p.names.index("Hold")]
        self.peak_speed=0.
        self.min_z=1.
        self.grasp_start=p.path.t[p.names.index("Grip")]
        self.pair_ids=np.array(list(mon.pad)+list(mon.pad_alias))
        self.dock=0.
        self.initial_slide=0.
        self.post=None
        self.end_gap=0.
        self.earliest=None

    def loads(self,pairs):
        m,v=self.mon.m,self.mon.v
        forces=np.zeros((2,len(self.pad)))
        contact=v.contact
        flex=contact.flex
        if len(flex):
            self.indent=max(self.indent,-contact.dist[(flex>=0).any(axis=1)].min(initial=0.))
        for j in np.flatnonzero(np.isin(contact.geom,self.pair_ids).any(axis=1)):
            a,b=pairs[j]
            if b!=-1 or a not in self.pad:
                continue
            idx=flex[j].max()
            assert 0<=idx<m.nflex
            mj.mj_contactForce(m,v,j,self.wrench)
            forces[int(idx!=m.nflex-1),self.pad.index(a)]+=self.wrench[0]
        self.high_force=max(self.high_force,forces[0].max())
        self.peak_other=max(self.peak_other,forces[1].max())
        return forces

    def patches_at_lift(self):
        top=self.x[self.top]
        for i,tcp in enumerate(self.tcp):
            d=np.linalg.norm(top-(tcp-[0,0,.025]),axis=1)
            ids=np.where(d<=max(.018,d.min()+.0001))[0]
            self.patches[i]=(ids,top[ids]-tcp)

    def sample(self,t,phase,pairs):
        m,v=self.mon.m,self.mon.v
        top=self.x[self.top]
        z=self.z
        if z["task"]=="sock":
            self.width=min(self.width,self.wheel.actual(v,self.servo))
            self.mon.flag("wheel_width",self.width<.005)
        self.iterations=max(self.iterations,max(v.solver_niter))
        if not self.external:
            self.strain=max(self.strain,np.max(abs(v.flexedge_length/m.flexedge_length0-1.)))
        self.min_z=min(self.min_z,self.x[:,2].min()-z["room"]["z"])
        motion=np.linalg.norm(self.x-self.last,axis=1)/.005
        self.peak_speed=max(self.peak_speed,max(motion))
        self.last[:]=self.x
        forces=self.loads(pairs)
        load=forces[0].min()
        rival=forces[1].max()
        if forces.max()>.001 and self.earliest is None:
            self.earliest=t
        if t<self.grasp_start:
            self.dock=np.linalg.norm(v.body("base").xpos[:2]-[z["room"]["drive"],0.])
        if t<self.take-1.e-7 and t>=self.take-.120001:
            self.acquisition.append(load)
        if t<self.grasp_start-.65:
            self.initial_slide=max(self.initial_slide,np.max(np.linalg.norm(
                top[:,:2]-self.ref[self.top,:2],axis=1)))
        if self.before is None and t>=self.grasp_start-.65:
            self.before=self.x.copy()
        base=self.ref if self.before is None else self.before
        rise=top[:,2]-base[self.top,2]
        height=rise.max()
        fraction=self.facets[-1].mass_fraction@(rise>=.025)
        self.peak=max(self.peak,height)
        if self.take-1.e-7<=t<self.hold+.35-1.e-7:
            if not self.patches:
                self.patches_at_lift()
            self.grasp_frames.append(load)
            for i,tcp in enumerate(self.tcp):
                ids,offset=self.patches[i]
                d=np.linalg.norm(top[ids]-tcp-offset,axis=1)
                self.slip=max(self.slip,np.percentile(d,90))
        if phase=="Hold":
            self.dwell.append((height,fraction,load,rival))
            self.second=max(self.second,rival)
        if self.before is not None:
            for j,a in enumerate(self.facets[:-1]):
                part=slice(*self.ends[j:j+2])
                delta=self.x[part]-base[part]
                self.other_lift=max(self.other_lift,delta[:,2].max())
                self.other_drag=max(self.other_drag,np.linalg.norm(a.mass_fraction@delta[:,:2]))
        if phase=="Release" and self.post is None:
            self.post=np.array(self.tcp)
        if t>=self.p.duration-.35:
            self.tail=max(self.tail,forces.max())
            self.end_speed=max(self.end_speed,np.percentile(motion,95))
            self.end_gap=min(self.mon.servo.gap()[["ab".index(h)*2+j
                                                    for h in self.servo for j in range(2)]])*2.
        if self.p.duration-t<.01 or t+1.e-7>=len(self.trace)*.20:
            self.trace.append([t,phase,*np.ravel(self.tcp),height,fraction,load,rival,self.slip])
        return dict(lift=height*1000,load=load,other=rival,tip=self.mon.margin*1000,
                    phase=phase,raised=fraction,article=z["task"],wrist_Nm=self.mon.max_moment)

    def finish(self):
        mon=self.mon
        assert len(self.acquisition)==24 and len(self.dwell)==70
        h,m,f,_=np.array(self.dwell).T
        held=np.mean(f>=.05)
        carried=np.mean(np.array(self.grasp_frames)>=.05)
        closed=np.mean(np.array(self.acquisition)>=.05)
        retreat=min(np.linalg.norm(np.asarray(self.tcp)-self.post,axis=1))
        limit=min(a.thickness for a in room.pieces(self.z["room"]))*0.5
        for name,test in (("park",self.dock>.015),("acquire",closed<.9),
                          ("pair",held<.90 or carried<.90),("lift",min(h)<.04 or min(m)<.05),
                          ("slip",self.slip>.012),("lower_bite",self.second>=.05),
                          ("second",self.other_lift>=.008 or self.other_drag>=.010),
                          ("release",self.tail>.001 or self.end_gap<.030 or retreat<.040),
                          ("settle",self.end_speed>.05),("strain",self.strain>.25),
                          ("penetration",self.indent>limit or self.min_z<0.)):
            mon.flag(name,test)
        return dict(vertices=[len(a.vertices) for a in self.facets],peak_mm=self.peak*1000.,
                    hold_mm=min(h)*1000.,raised=min(m),peak_contact_N=self.high_force,held=held,
                    contact_s=self.earliest,carry=carried,bite=closed,lower_N=self.second,
                    lower_peak_N=self.peak_other,lower_lift_mm=self.other_lift*1000,
                    lower_drag_mm=self.other_drag*1000,end_gap_mm=self.end_gap*1000,
                    tail_N=self.tail,settle_m_s=self.end_speed,retreat_mm=retreat*1000.,
                    slip_mm=self.slip*1000.,peak_strain=self.strain,indent_mm=self.indent*1000.,
                    initial_slide_mm=self.initial_slide*1000.,dock_mm=self.dock*1000.,
                    min_z_mm=self.min_z*1000.,peak_speed_m_s=self.peak_speed,
                    wheel_mm=self.width*1000. if self.z["task"]=="sock" else None,
                    peak_iterations=int(self.iterations),trace=self.trace)


def film(capture,t,s,values):
    from .film import camera
    d=s.z["room"]
    a=s.x[s.top].mean(axis=0)
    cams=[camera((d["drive"]*.65+.25,0.,.64),2.46,53,-16),
          camera(a,.67 if len(s.tcp)>1 else .51,41,-24)]
    capture.frame(s.mon.m,s.mon.v,t,values,cams,[("Lift","lift","mm",None),
                  ("Weakest finger","load","N",None),("Other layer","other","N",.05),
                  ("Tip margin","tip","mm",-30)],values["phase"])


def solve(c,row,capture=None):
    z,p,info=room.prepare(c)
    if not info["executed"]:
        events=info["stops"][-1]["flags"]
        row.update(assets_sha256=digest(canonical(z).encode()),metrics=info,cause="reference",
                   outcome="fail",events=events,event_s={k:0. for k in events})
        return
    b,m,v,xml=room.build(c,z,p)
    row["assets_sha256"]=digest(xml.encode())
    servo=instruments.loop(b,m,v,z)
    mon=Monitor(b,m,v,servo)
    task=Pickup(mon,z,p)
    metrics=dict(initial_sha256=home.state_hash(v))
    guides=mon.center_recorder(metrics)
    dt=b.dt
    sample=round(.005/dt)
    steps=round(p.duration/dt)
    wrist=on_path(servo,z,steps,p.phase)
    frames=0
    checkpoint=None
    if (c["task"]=="pile" and c["mode"]=="M" and not capture and
            not row["batch"].startswith("replay-") and c.get("dt",.00025)==.00025):
        from .flex_resume import FlexState
        checkpoint=FlexState(row,task,wrist,guides,metrics)
    first=checkpoint.load() if checkpoint else 0
    start=time.perf_counter()
    for i in range(first,steps):
        t=i*dt
        if t+1e-7>=servo.next:
            phase,poses,x,vel,closed=p.at(round(t,7))
            forces=tuple(-p.effort if s in closed else None for s in "aabb")
            servo.drive(poses,x,vel,close=instruments.Jaws(.5*p.gap,force=forces))
        guides.before()
        wrist.drive.update(i)
        mj.mj_step(m,v)
        iterations=int(max(v.solver_niter))
        task.iterations=max(task.iterations,iterations)
        if iterations>=m.opt.iterations:
            mon.events.setdefault("iteration_cap",round(t,6))
        wrist.sample()
        guides.observe(t)
        if checkpoint and (i+1)%400==0 and i+1<steps and not any(v.warning.number):
            checkpoint.save(i+1,checkpoint.elapsed+time.perf_counter()-start)
        if i%sample:
            continue
        if v.time<t or not np.isfinite(v.qpos).all() or any(v.warning.number):
            row.update(outcome="fail",metrics=dict(info,instability_s=t,warnings=v.warning.number.copy()),
                       events=["solver"],event_s={"solver":t},cause="simulation")
            return
        pairs=mon.sample(t,sample*dt,task.allowed)
        values=task.sample(t,phase,pairs)
        if capture and t+1.e-7>=frames/capture.fps:
            film(capture,t,task,values)
            frames+=1
    wall=time.perf_counter()-start+(checkpoint.elapsed if checkpoint else 0.)
    if getattr(servo,"stale",False):
        mon.flag("timeout",True)
    extra=task.finish()
    extra.update(native_solver=mj.mjtSolver(m.opt.solver).name,max_iterations=m.opt.iterations)
    metrics.update(final_sha256=home.state_hash(v))
    wrist.finish(metrics,mon)
    mon.finish(row,metrics)
    row["metrics"]={**info,**extra,**{k:v for k,v in row["metrics"].items() if k in KEEP}}
    row["performance"]=dict(steps_s=steps/wall,wall_s=wall,sim_s_per_s=p.duration/wall)
    if checkpoint:
        row["performance"]["checkpoint"]=checkpoint.report()
    if set(row["events"])&{"strain","penetration","iteration_cap"}:
        row["cause"]="simulation"
