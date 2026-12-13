"""A complete, single-item dishwasher cycle without resetting the robot or appliance."""
from dataclasses import dataclass
import math

import mujoco as mj
import numpy as np
from .bridge import standby

from . import appliance as app, dish, instruments, rack_observation
from .path import Path
from .ledger import digest
from .machine import Build,DESIGNS,vec
from .monitor import Monitor

PARK = np.array([.19+app.BASE,.195,.66,0,-1.36,0])
STAGES = ("dooropen","rackout","transfer","rackin","doorclose")


@dataclass
class Stage:
    name: str
    path: Path
    asset: dict
    release: float
    goal: float = 0.
    start: float = 0.

    def pose(self,t):
        values=self.path.at(t)[0]
        if self.name=="transfer":
            return np.r_[values,0,0,0]
        if self.name in STAGES:
            return app.target(self.asset,*values)
        return values

    def grip(self):
        if self.name=="transfer":
            return "ceramic"
        if self.name in STAGES:
            return "sleeve" if self.name.startswith("door") else "bar"
        return None


def reconnect(start,end,via,offset=.12):
    rows=[[0.,*start]]
    for p in [*via,end]:
        d=np.array(p)-rows[-1][1:]
        dz=abs(d[2])+offset*abs(d[4])
        seconds=max(1.35,2.*dz/.174,9*np.linalg.norm(d[:2]),1.4*max(abs(d[3:])))
        rows.append([rows[-1][0]+round(seconds,2),*p])
    return Stage("transit",Path(rows),{},0)


def slow_descent(stage,offset,limit):
    """Re-time each rest-to-rest curve using the wrist pivot height.

    Angle and tool offset move together on the door arc. Sample the whole
    curve, then round up to a command tick. Preserve each stationary dwell.
    """
    if not 0 < limit <= .12:
        raise ValueError("invalid vertical speed")
    original=stage.path
    times=[0.]
    for t0,t1 in zip(original.t,original.t[1:]):
        heights=[]
        for u in np.linspace(t0,t1,101):
            pose=stage.pose(u)
            heights.append(pose[2]+offset*math.sin(pose[4]))
        need=max(-np.diff(heights))*100*1.001/limit
        times.append(round(times[-1]+max(t1-t0,math.ceil(200*need)/200),6))
    stage.release=float(np.interp(stage.release,original.t,times))
    stage.path=Path(np.column_stack([times,original.values]))


def program(c):
    k=dict(c,lip=c.get("lip",.019),tray=.85,tray_x=.43,x=.68)
    path,release,source,finish,tray,rack=dish.trajectory(k)
    if "pickup" in c:
        path.values[:4,:2]+=c["pickup"]
    main=[]
    for name in STAGES:
        if name=="transfer":
            main.append(Stage(name,path,k,release))
        else:
            local=dict(c,task=name)
            move,_,end,when=app.trajectory(local)
            main.append(Stage(name,move,local,when,end))
    door_via=[[.374,-.501,.494,0,.32,math.pi/2],[.535,-.175,.55,0,0,math.pi/2]]
    tray_via=[[.48,-.146,.733,0,0,0],[.46,-.082,1.238,0,0,0]]
    rack_via=[[.515,-.149,.658,0,0,0]]
    if c.get("clearbar"):
        rack_via.insert(0,[.328,-.165,.610,0,0,math.pi/2])
    via=[door_via, tray_via if c["task"]=="load" else rack_via,
         (rack_via if c["task"]=="load" else tray_via)[::-1],door_via[::-1]]
    plan=[main[0]]
    for i,item in enumerate(main[1:]):
        previous=plan[-1]
        plan.append(reconnect(previous.pose(previous.path.duration),item.pose(0),via[i],DESIGNS[c.get("design","belt")].offset))
        plan.append(item)
    now=0
    for s in plan:
        if c.get("descent"):
            slow_descent(s,DESIGNS[c["design"]].offset,c["descent"])
        if s.grip() and c.get("jaw_wait"):
            wait=c["jaw_wait"]
            if not (s.path.t[-4]<s.release<s.path.t[-3]
                    and np.array_equal(s.path.values[1],s.path.values[2])
                    and np.array_equal(s.path.values[-4],s.path.values[-3])):
                raise ValueError("Closing and opening must be stationary")
            ticks=np.array(s.path.t)
            ticks[2:]+=wait
            ticks[-3:]+=wait
            s.release+=wait
            s.path=Path(np.column_stack((ticks,s.path.values)))
        s.start=now
        now+=s.path.duration
    return plan,now,source,finish,tray,rack


def reference(c,radius=.120,pickup=(0.,0.)):
    # A fixed fixture drawing, a known direction and two numbers from the
    # image. Never pass plant parameters into the observed plan.
    cmd={k:c[k] for k in ("task","design","extension","extra","lip","clearbar","descent")}
    if "jaw_wait" in c:
        cmd["jaw_wait"]=c["jaw_wait"]
    return program(dict(cmd,radius=radius,pickup=pickup))[:2]


def build(c):
    plan,duration,source,finish,tray,rack=program(c)
    b=Build(DESIGNS[c["design"]],c.get("dt",.001),c.get("contact",.005),
            c["seed"] if c.get("variation") else None)
    b.flags='<flag multiccd="enable"/>'
    relative=np.array([app.BASE,0,0,0,0,0])
    b.configure_pad(c)
    b.base([(1,standby(c,PARK)-relative),(-1,plan[0].pose(0)-relative)],.064)
    for tag in "ab":
        b.equalities.append(f'<joint joint1="{tag}l" joint2="{tag}r" polycoef="0 1 0 0 0" solref=".003 1" solimp=".94 .99 .001"/>')
    stop=c.get("stop",.014)
    trim=dish.cradle("well",rack-app.RACK+[app.STROKE,0,0],.135,stop=stop).split("/>",1)[1]
    app.fixture(b,c,0,0,trim.replace("<geom ",'<geom mass="0" '))
    b.bodies.append(dish.saddle("tray",tray,c["saddle"],stop=stop) if c.get("saddle")
                    else dish.cradle("tray",tray,.135,stop=stop))
    r=c["radius"]
    xyz=source+[c.get("dx",0),c.get("dy",0),r+.00025]
    if c["task"]=="unload":
        xyz[0]+=app.STROKE
    b.bodies.append(f"""
      <geom name="cabinet" type="box" size=".138 .114 {(tray[2]-.044)/2}"
         pos="{tray[0]+.018} {tray[1]+.01} {(tray[2]-.044)/2}" rgba=".39 .47 .53 1"/>
      <body name="dish" pos="{vec(xyz)}">
        <freejoint name="plate"/>
        <geom name="ceramic" type="cylinder" size="{r} {c['thickness']/2}" euler="1.5707963268 0 0"
           mass="{c['mass']}" priority="3" {rack_observation.law(c)} friction="{c['mu']} .002 {rack_observation.resistance(c)}" rgba=".94 .73 .4 1"/>
      </body>""")
    m,v,xml=b.create()
    v.qpos[0]=app.BASE
    mj.mj_forward(m,v)
    return b,m,v,xml,plan,duration,source,finish


def solve(c,row,capture=None):
    b,m,v,xml,plan,duration,source,finish=build(c)
    row["assets_sha256"]=digest(xml.encode())
    probe=rack_observation.Record(c,m,v,source) if "outbound" in c else None
    servo=instruments.loop(b,m,v,c,home=app.BASE)
    mon=Monitor(b,m,v,servo)
    center=c.get("inspect",False)
    vision=None
    observed={}
    flex=None
    if b.flexible:
        from .shoe_joint import Record
        flex=Record(b,m,v,observed)
    if c.get("jaw_wait"):
        observed["jaw_schedule"]={}
    guides=mon.center_recorder(observed)
    handle=None
    if "handle_cap" in c:
        from .door_grip import Handle
        handle=Handle(c,mon.audit,observed)
    if center:
        plan,duration=reference(c)
        if c["mode"]=="A":
            from .appliance_view import CAMERAS, Checkpoints
            from .depth import Synthetic
            log=observed.setdefault("size_trace",[]) if c.get("size_trace") else None
            vision=Checkpoints(Synthetic(CAMERAS[1],c["seed"],blind=c.get("blind",0)),c["task"],log)
            observed["checks"]=vision.log
            accepted=vision.observe(m,v,"initial")
            if log is not None:
                score_size(v,c,log)
            row["retries"]=vision.repeats
            if not accepted:
                row.update(outcome="fail",cause="perception",events=["initial_veto"],
                           event_s={"initial_veto":0.},metrics=dict(**observed,duration_s=0.))
                return
    plate=v.body("dish")
    tcp=v.site("btcp").xpos
    ceramic=m.geom("ceramic").id
    supports=["rack"] if c["task"]=="load" else (["trayv-1","trayv1"] if c.get("saddle") else ["tray"])
    dest={m.geom(tag).id for tag in supports}
    observer=support=None
    if c.get("measure_rim"):
        from .rim import Support
        from .witness import Witness
        observer=Witness(m,v,c,observed)
        support=Support(m,v,c,observed,dest)
    def in_seat(a,g):
        return (a==ceramic and g in dest) or (g==ceramic and a in dest)
    right={m.geom("b"+k+"pad").id for k in "lr"}
    targets={stage.name:m.geom(stage.grip()).id for stage in plan if stage.grip()}
    angle=v.joint("panel")
    rack=v.joint("basket")
    load=c["task"]=="load"
    radius=c["radius"]
    patch=None
    if c.get("rim_patch"):
        from .rim import Patch
        observed["rim"]={}
        patch=Patch(m,v,ceramic,observed["rim"])
        if c.get("rim_bound"):
            patch.guard(mon.audit if b.jaw_series else None)
    sweep=None
    if c.get("cover_probe") and not (c.get("guide_sweep") and c.get("build_mass") in ("guard","margin")
                                     and c.get("rim_clearance")==.002 and c["task"]=="unload"):
        raise ValueError("Cover comparison requires the full unload trajectory")
    if c.get("guide_sweep"):
        if not (c.get("check_descent") and patch and patch.bound and c.get("rim_clearance")):
            raise ValueError("The full sweep requires the original checks")
        from .rim_clearance import Sweep,flags
        if b.shield:
            from .shield import Sweep
        sweep=Sweep(m,v,ceramic,round(max(151.,duration)/b.dt)+1)
    creep=None
    if "carry_ratio" in c:
        from .rim_drift import Creep
        creep=Creep(m,v,patch,c["carry_ratio"],observed)
    states={}
    peak_angle=peak_slide=impact=slip=0.
    acquired=False
    lifts=[]
    first_grasp=None
    active=plan[0]
    pos=frames=0
    latched=False
    sample=round(.005/b.dt)
    carried=False
    landed=False
    unseated=0
    max_offset=np.zeros(3)
    peak_tilt=0.
    tool=targets[active.name]
    allowed={(p,tool) for p in right}
    touch=getattr(servo,"sensor",None)
    descent={}
    loss=peak_loss=0.
    down_axes=servo.dof[::6]
    checked=set()
    from .wrist_load import on_path
    steps=round((max(151.,duration) if center else duration)/b.dt)
    def phase_at(t):
        stage=next(p for p in reversed(plan) if t+1.e-7>=p.start)
        if stage.grip() and t>stage.start+stage.release:
            return stage.name+" retreat"
        return stage.name
    wrist=on_path(servo,c,steps,phase_at)
    def extra():
        if flex:
            flex.flush(mon.events)
        if wrist and wrist.n:
            wrist.finish(observed,mon)
        if sweep is not None:
            out=sweep.result()
            observed["guide_sweep"]=out
            if c.get("cover_probe"):
                from .cover_probe import evaluate
                observed["cover_probe"]=evaluate(sweep,out,b.dt)
            for event in flags(out,c["rim_clearance"]):
                mon.events.setdefault(event,out.get("closest_s",mon.t))
        return dict(**observed,descent=descent,max_descent_mps=max(descent.values(),default=0.),
                    touch_loss_ms=peak_loss*1000) if c.get("check_descent") else {}
    for i in range(steps):
        if i>=round(duration/b.dt):
            break
        t=i*b.dt
        if pos+1<len(plan) and t+1e-7>=plan[pos+1].start:
            if probe and active.name=="rackout":
                probe.complete(t,states,mon.events,row)
                return
            pos+=1
            active=plan[pos]
            tool=targets.get(active.name)
            allowed={(p,tool) for p in right}
            acquired=False
        name=active.name
        u=t-active.start
        transfer=name=="transfer"
        close=active.path.t[1]+.05 if tool is not None else math.inf
        enter=active.path.t[2] if tool is not None else math.inf
        if creep and transfer:
            creep.adjust(t,u,enter,active.release)
        if tool is not None and c.get("jaw_wait") and name not in observed["jaw_schedule"]:
            from .rack import schedule
            observed["jaw_schedule"][name]=schedule(c,close,enter,active.release,
                                                    active.path.t[-3],active.start)
        if probe:
            probe.sample(i,t)
        if center and tool is not None and name not in checked and u>=active.path.duration-.24-1e-7:
            checked.add(name)
            if vision:
                accepted=vision.observe(m,v,name)
                if log is not None:
                    score_size(v,c,log)
                row["retries"]=vision.repeats
                if not accepted:
                    fault=name+"_veto"
                    row.update(outcome="fail",cause="perception",events=[fault],event_s={fault:t},
                               metrics=dict(**extra(),duration_s=t,stages=states,prior_flags=mon.events,
                                            **servo.metrics()))
                    return
            if name=="rackout":
                if vision:
                    item=vision.log[name]["item"]
                    size=item["radius"]
                    delta=np.array([item["dx"],item["dy"]])
                else:
                    size=radius
                    delta=plate.xpos[:2]-source[:2]
                revised,duration=reference(c,size,delta)
                plan[pos+1:]=revised[pos+1:]
                observed.update(reference_radius=size,correction_mm=delta*1000,
                                center_error_mm=np.linalg.norm(plate.xpos[:2]-source[:2]-delta)*1000)
                if probe:
                    probe.finish(i,t,observed,states,mon.events,row)
        if t+1e-7>=servo.next:
            pose=active.pose(u)
            override=()
            if active.grip() and close<=u<active.release:
                force=-min(1.,.15+(u-close)/.22)*b.d.squeeze
                if handle and name=="doorclose":
                    handle.begin(v,t)
                    force=handle.apply(name,force)
                override=(None,None,force,force)
            drive=instruments.Jaws(.032,1200.,12.,override)
            servo.drive([standby(c,PARK),pose],app.BASE,close=drive)
            if touch:
                watch=bool(active.grip()) and enter<=u<active.release
                loss=loss+.005 if watch and touch.contacts("b")<2 else 0.
                peak_loss=max(peak_loss,loss)
                if loss>=.060-1e-8 or servo.stale:
                    fault="timeout" if servo.stale else "grip_abort"
                    row.update(outcome="fail",events=[fault],event_s={fault:t},
                        cause="control",metrics=dict(**extra(),duration_s=t,stage=name,stages=states,
                        prior_flags=mon.events,**servo.metrics()))
                    return
        app.latch(v,c["latch"])
        incoming=abs(v.joint("plate").qvel[2])
        if guides:
            guides.before()
        if handle:
            handle.record(name,t)
        if observer:
            observer.before()
        if wrist and wrist.drive:
            wrist.drive.update(i)
        mj.mj_step(m,v)
        if flex and not flex.observe(name,t,mon.events):
            flex.flush(mon.events)
            row.update(outcome="fail",cause="simulation",events=list(mon.events),event_s=mon.events,
                       metrics=dict(instability_s=t,stage=name,stages=states,shoe_flex=observed["shoe_flex"]))
            return
        if wrist:
            wrist.sample()
        if sweep is not None and transfer:
            sweep.record(t)
        if observer:
            observer.observe(t,mon)
            if transfer:
                support.observe(u,dict(lift=active.path.t[3],lower=active.path.t[5],
                                       release=active.release))
        if guides:
            guides.observe(t)
        if c.get("rim_bound"):
            patch.watch(t,b.dt)
            if observed["rim"]["contact_N"]>0.:
                mon.events.setdefault("guide_clearance",t)
        if c.get("check_descent"):
            descent[name]=max(descent.get(name,0.),-min(v.qvel[down_axes]))
        if transfer and not landed and u>3 and abs(plate.xpos[2]-finish[2]-radius)<.012:
            if any(in_seat(a,g) for a,g in v.contact.geom):
                impact=incoming
                landed=True
        peak_angle=max(peak_angle,abs(angle.qvel[0]))
        peak_slide=max(peak_slide,abs(rack.qvel[0]))
        if i%sample:
            continue
        if v.time<t:
            row.update(outcome="fail",metrics={"instability_s":t},events=["solver"],cause="simulation")
            return
        pairs=mon.sample(t,sample*b.dt,allowed)
        if transfer and c.get("rim_clearance"):
            gap=patch.measure(t,sample*b.dt)
            mon.flag("guide_clearance",gap<c["rim_clearance"])
        held={a for a,g in pairs if a in right and g==tool}
        seated=any(in_seat(a,g) for a,g in pairs)
        R=plate.xmat.reshape(3,3)
        tilt=math.degrees(math.acos(min(1.,abs(R[1,1]))))
        peak_tilt=max(tilt,peak_tilt)
        mon.flag("panel_rate",peak_angle>.5)
        mon.flag("rack_rate",peak_slide>.25)
        mon.flag("fallen",plate.xpos[2]<.31+radius-.015 or tilt>25.)
        if active.grip():
            if enter-.10<u<=enter+1e-7:
                acquired |= len(held)==2
                first_grasp=R.T@(tcp-plate.xpos)
                if creep and transfer:
                    creep.ready(tcp-plate.xpos)
            if enter+1e-7<u<active.release-1e-7:
                mon.flag(name+"_grip",len(held)<2,.05 if transfer else .08)
                if transfer:
                    drift=R.T@(tcp-plate.xpos)-first_grasp
                    if creep:
                        creep.sample(t,sample*b.dt,plate.xpos,R,tcp-plate.xpos,drift)
                    slip=max(slip,np.linalg.norm(drift))
                    if patch:
                        patch.sample(t,sample*b.dt,plate.xpos,R,drift)
                    lift_end=active.path.t[3]
                    across_end=active.path.t[5]
                    if lift_end-.1<u<lift_end:
                        lifts.append(plate.xpos[2]-source[2]-radius)
                    if lift_end<=u<across_end:
                        supported=any((a==ceramic and g not in right) or (g==ceramic and a not in right)
                                      for a,g in pairs)
                        mon.flag("support",supported)
                    mon.flag("slip",slip>.010)
                else:
                    joint=angle if name.startswith("door") else rack
                    drift=np.linalg.norm(tcp-app.target(active.asset,joint.qpos[0])[:3])
                    mon.flag(name+"_drift",drift>.015)
            if u>active.path.duration-.25-1e-7:
                mon.flag(name+"_acquire",not acquired)
                if transfer:
                    delta=abs(plate.xpos-finish-[0,0,radius])
                    max_offset=np.maximum(max_offset,delta)
                    unseated+=int(not seated)
                    mon.flag("lift",not lifts or min(lifts)<.13)
                    mon.flag("placement",not seated or tilt>6 or np.any(delta>[.015,.008,.006]))
                    mon.flag("impact",not landed or impact>.12)
                    sep=np.linalg.norm(tcp-plate.xpos)-radius
                    mon.flag("transfer_release",bool(held) or sep<.08)
                    carried=landed and seated
                    states[name]=dict(acquired=acquired,placed=seated,error_mm=delta*1000,
                                      separation_mm=sep*1000,tilt=tilt)
                else:
                    door=name.startswith("door")
                    joint=angle if door else rack
                    sep=np.linalg.norm(tcp-app.target(active.asset,joint.qpos[0])[:3])
                    tol=math.radians(3 if active.goal else 1) if door else .008
                    diff=abs(joint.qpos[0]-active.goal)
                    mon.flag(name+"_end",diff>tol or abs(joint.qvel[0])>(.10 if door else .02))
                    mon.flag(name+"_release",bool(held) or sep<.060)
                    states[name]=dict(acquired=acquired,error=diff,separation_mm=sep*1000)
        if capture and t+1e-6>=frames/capture.fps:
            from .film import camera
            phase=dict(dooropen="Open",doorclose="Close",rackout="Rack out",rackin="Rack in",
                       transfer="Transfer",transit="Reposition")[name]
            if active.grip() and u>active.release:
                phase="Release" if u<active.release+.5+c.get('jaw_wait',0.) else "Retreat"
            cams=[camera((.53,-.1,.67),2.34,67,-24),camera(tcp,.60,130,-19)]
            values=dict(door=math.degrees(angle.qpos[0]),rack=1000*rack.qpos[0],
                        height=plate.xpos[2]*1000,contacts=len(held),x=tcp[0],y=tcp[1],z=tcp[2])
            labels=[("Door angle","door","deg",None),("Rack travel","rack","mm",None),
                    ("Plate height","height","mm",None),("Pads touching","contacts","",None)]
            if c.get("drive_view"):
                values.update(slip=slip*1000,slider=observed["jaw_drive"]["b"]["slider_mm_s"],
                              bound=observed["rim"]["bound_mm"])
                if transfer:
                    cams[1]=camera(tcp,.405,136,-13)
                if observed["rim"]["bound_s"] is not None:
                    labels=[("Min bound","bound","mm",-2),("Peak slide","slider","mm/s",40),
                            ("Plate drift","slip","mm",10),labels[3]]
            capture.frame(m,v,t,values,cams,labels,phase)
            frames+=1
    final=finish+[app.STROKE-rack.qpos[0] if load else 0.,0,radius]
    delta=abs(plate.xpos-final)
    latched=abs(angle.qpos[0])<=math.radians(1) and abs(rack.qpos[0])<=.008
    if support:
        support.finish(mon)
    mon.flag("final",not all([carried,seated,latched]) or tilt>6 or np.any(delta>[.015,.008,.006]))
    if c.get("check_descent"):
        mon.flag("descent",max(descent.values())>.12)
        mon.flag("budget",duration>150)
    mon.finish(row,dict(**extra(),placement_gap_samples=unseated,placement_max_mm=max_offset*1000,
            stages=states,duration_s=duration,peak_panel_rps=peak_angle,
            peak_rack_mps=peak_slide,lift_mm=min(lifts,default=0)*1000,slip_mm=slip*1000,
            impact_mps=impact,final_mm=delta*1000,tilt_deg=tilt,peak_tilt_deg=peak_tilt,
            seated=seated,latched=latched,grip_ratio=2*b.d.squeeze*c["mu"]/(c["mass"]*9.81)))


def score_size(v,c,log):
    """Record geometric bias after a decision, outside the camera pipeline."""
    g=v.geom("ceramic")
    tilt=g.xmat[8]
    height=c["radius"]*math.sqrt(max(0.,1.-tilt*tilt))+.5*c["thickness"]*abs(tilt)
    for row in reversed(log):
        if row["key"]!=log[-1]["key"]:
            return
        if "top_mm" in row:
            top=1000*(g.xpos[2]-row["slot_m"][2]+height)
            row.update(true_mm=top,image_bias_mm=row["top_mm"]-top,
                       shape_bias_mm=top-2.*row["radius_mm"])
