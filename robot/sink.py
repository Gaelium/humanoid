"""Contact wash between passive sprung rails, geometric rinse and separate drain tray."""
import math

import numpy as np
from .bridge import standby
import mujoco as mj

from . import dish, instruments, depth, appliance_view
from .ledger import digest
from .machine import Build, DESIGNS, vec, METAL, DARK, GREEN
from .monitor import Monitor
from .path import Path

DIRTY = np.array([.520, .28,.82])
CLEAN = np.array([.520,-.28,.82])
RAIL = np.array([.665,0,.78])
RINSE = np.array([.400,0,.78])
PARK = np.array([.19,.195,.66,0,-1.36,0])
BRUSH_RADIUS = .013
LENGTH = .123
PAD_LIP = .019
CAMERA=depth.Camera((.105,-1.50,1.27),(.528,0.,.89))


def drain_tray(c):
    return CLEAN-[0,0,c.get("tray_drop",0.)]


def stations(c):
    return (RAIL+np.array([c.get("rail_shift",0.),0.,0.]),
            RINSE+np.array([c.get("rinse_shift",0.),0.,0.]))


def projection(radius,half,component):
    return radius*math.sqrt(max(0.,1.-component**2))+half*abs(component)


def trajectory(c):
    rail,rinse=stations(c)
    dest=drain_tray(c)
    r=c["radius"]
    lip=c.get("lip",PAD_LIP)
    z=2*r+lip
    rows=[[0,*(DIRTY+[0,0,z+.08])],[1.,*(DIRTY+[0,0,z])],[1.50,*(DIRTY+[0,0,z])]]
    if c.get("inspect"):
        # The initial hand pose is fixed independently of the disc template.
        home=DIRTY+[0.,0.,.352]
        source=DIRTY+[*c.get("pickup",[0.,0.]),z]
        rows=[[0.,*home],[2.05,*source],[2.55,*source]]
    wait=c.get("jaw_wait",0.)
    rows[2][0]+=wait
    when={}
    def move(dt,target,name=None):
        if c.get("descent") and target[2]<rows[-1][3]:
            dt=max(dt,math.ceil(1.875*(rows[-1][3]-target[2])/c["descent"]*100.)/100.)
        rows.append([round(rows[-1][0]+dt,6),*target])
        if name:
            when[name]=rows[-1][0]
    lift=DIRTY[2]+z+.148
    move(1.95,[*rows[-1][1:3],lift],"lift")
    move(3.25,[rail[0],0,lift])
    upper=rail+[0,0,.04+z]
    lower=rail+[0,0,lip+c.get("top_gap",.070)]
    move(1.8,upper,"wash")
    for _ in range(c.get("cycles",2)):
        move(2.86,lower)
        move(2.86,upper)
    when["wash_end"]=rows[-1][0]
    move(1.8,[rail[0],0,lift])
    move(2.8,[rinse[0],0,lift])
    move(1.8,rinse+[0,0,z+.04],"rinse")
    move(3.05,rinse+[0,0,lip+.044])
    move(3.05,rinse+[0,0,z+.04],"drain")
    move(1.2,rinse+[0,0,z+.04],"drain_end")
    move(1.8,[rinse[0],0,lift])
    move(3.2,[dest[0],dest[1],lift],"lower")
    move(2.,dest+[0,0,z])
    move(.19,dest+[0,0,z],"release")
    move(.36+wait,dest+[0,0,z])
    move(1.42,dest+[0,0,z+.112])
    move(.50,dest+[0,0,z+.112])
    if wait:
        when['jaw_wait']=wait
    return Path(rows),when


def basin(c):
    # All wet-side furniture is stationary. The brush geoms alone slide outwards.
    rail,rinse=stations(c)
    mount_x=".665" if rail[0]==RAIL[0] else rail[0]
    spray_x=".4" if rinse[0]==RINSE[0] else rinse[0]
    parts=[]
    h=(drain_tray(c)[2]-.042)/2
    for name,xyz,size in [
        ("basin",(.565,0,.493),(.31,.157,.012)),
        ("front",(.266,0,.649),(.011,.157,.144)),
        ("back",(.864,0,.649),(.011,.157,.144)),
        ("near",(.565,-.149,.649),(.29,.008,.144)),
        ("far",(.565,.149,.649),(.29,.008,.144)),
        ("dirtybase",(.520,.28,.389),(.155,.121,.389)),
        ("drybase",(.520,-.28,h),(.155,.121,h))]:
        parts.append(f'<geom type="box" name="{name}" pos="{vec(xyz)}" size="{vec(size)}" rgba=".35 .50 .57 1"/>')
    for side in (1,-1):
        name="rail"+str(side)
        gap=c.get("gap",.004)
        face=side*(BRUSH_RADIUS+gap/2)
        rate=c.get("spring",700.)
        scale=c.get("slider_scale",1.)
        local=f' solref="{c["bristle_s"]} 1"' if "bristle_s" in c else ""
        parts.append(f"""
          <body name="{name}" pos="{vec(rail+[0,face,0])}">
            <joint name="{name}" type="slide" axis="0 {side} 0" range="0 .032"
                   stiffness="{rate}" damping="4" frictionloss=".04"/>
            <geom name="{name}" type="capsule" size="{BRUSH_RADIUS}" mass="{.073*scale}"{local}
                  fromto="{-LENGTH} 0 0 {LENGTH} 0 0" priority="4"
                  friction="{c.get('drag',.24)} .0004 .0001" condim="3" rgba=".12 .65 .58 1"/>
            <geom name="slider{side}" type="box" size=".125 .006 .011" mass="{.038*scale}"
                  pos="0 {side*.018} 0" rgba="{DARK}"/>
          </body>
          <geom name="mount{side}" type="box" size=".135 .029 .020" pos="{mount_x} {side*.111} .78" rgba="{METAL}"/>
          <geom name="spray{side}" type="box" size=".089 .021 .014" pos="{spray_x} {side*.118} .79" rgba="{GREEN}"/>
          <geom name="fan{side}" type="box" size=".124 .048 .016" pos="{spray_x} {side*.049} .78"
                contype="0" conaffinity="0" rgba=".22 .7 .98 .22"/>
        """)
    if c.get("valve"):
        parts.append(f"""
          <geom name="housing" type="box" size=".011 .063 .045" pos=".353 .285 .684" rgba="{DARK}"/>
          <body name="valve" pos=".324 .285 .684">
            <joint name="stem" type="slide" axis="1 0 0" range="0 .008" stiffness="900"
                   damping="7" frictionloss=".2" solreflimit=".004 1"/>
            <geom name="button" type="box" mass=".067" size=".006 .059 .034"
                  friction=".28 .001 .0001" rgba=".09 .59 .84 1"/>
          </body>""")
    return "".join(parts)


def valve_motion(c,when):
    pre=[c.get("valve_pre",.251),.285,.684,0.,0.,0.]
    push=[.318-.029+c.get("press",.011),.285,.684,0.,0.,0.]
    t=when["rinse"]
    end=when["drain"]
    side=standby(c,[.19,.285,.66,0.,-1.36,0.])
    stow=standby(c,PARK)
    lead=c.get("valve_lead",0.)
    if lead and (not c.get("sidebar") or not 0.<lead<t-4.8):
        raise ValueError("Valve lead requires an earlier feasible side waypoint")
    before=[[t-3.5-lead,*side]] if c.get("sidebar") else []
    after=[[end+3.1,*side]] if c.get("sidebar") else []
    delay=.85 if c.get("inspect") else 0.
    if after:
        after[0][0]+=delay
    return Path([[0,*stow],[t-4.8-lead,*stow],*before,[t-1.45,*pre],[t-.35,*push],
                 [end+.03,*push],[end+1.05,*pre],*after,[end+4.4+delay,*stow]])


def build(c):
    path,when=trajectory(c)
    b=Build(DESIGNS[c["design"]],c.get("dt",.001),c.get("contact",.005),
            c["seed"] if c.get("variation") else None)
    b.flags='<flag multiccd="enable"/>'
    mode=c.get("narrowphase")
    if mode:
        from . import witness
        witness.configure(b,mode)
    b.configure_pad(c)
    b.base([(1,standby(c,PARK)),(-1,[*path.at(0)[0],0.,0.,0.])],.064)
    for tag in "ab":
        b.equalities.append(f'<joint joint1="{tag}l" joint2="{tag}r" polycoef="0 1 0 0 0" solref=".003 1" solimp=".94 .99 .001"/>')
    xyz=DIRTY+[c.get("dx",0),c.get("dy",0),c["radius"]+.00025]
    insert=basin(c)
    if c.get("withdrawn"):
        insert=insert.replace(' .285 .684"',' .46 .684"')
    if c.get("occupied"):
        insert+=f'<geom name="obstruction" type="box" size=".037 .01 .11" pos="{vec(drain_tray(c)+[0.,0.,.11])}"/>'
    b.bodies.extend((insert,dish.saddle("dirty",DIRTY),dish.saddle("dry",drain_tray(c))))
    b.bodies.append(f"""
      <body name="dish" pos="{vec(xyz)}">
        <freejoint name="plate"/>
        <geom name="ceramic" type="cylinder" size="{c['radius']} {c['thickness']/2}" euler="1.5707963268 0 0"
           mass="{c['mass']}" priority="3" condim="4" friction="{c['mu']} .002 .0001" rgba=".94 .73 .4 1"/>
      </body>""")
    if mode=="polygon":
        geom,inertial=witness.polygon(b,c)
        original=f'type="cylinder" size="{c["radius"]} {c["thickness"]/2}"'
        b.bodies[-1]=b.bodies[-1].replace(original,geom).replace(
            '<freejoint name="plate"/>','<freejoint name="plate"/>'+inertial)
    xml=b.xml().replace('impratio="8"',f'impratio="{c.get("impratio",8)}"')
    m,v,xml=b.create(xml)
    return b,m,v,xml,path,when


def disc_grid(radius):
    extent=int(round(radius/.005))
    flat=np.arange(-extent,extent+1)*.005
    x,z=np.meshgrid(flat,flat)
    ok=(x*x+z*z)<=radius**2+1e-10
    return np.column_stack([x[ok],np.zeros(ok.sum()),z[ok]])


class Exposure:
    """Upper bound on possible bristle path and spray dwell, on the actual plate pose."""
    def __init__(self,r,c=None):
        self.rail,self.nozzle=stations(c or {})
        self.cells=disc_grid(r)
        self.wash=np.zeros((2,len(self.cells)))
        self.rinse=np.zeros(len(self.cells))
        self.r=r
        self.previous=None

    def score(self):
        return (np.mean(self.wash>=.020,axis=1),np.mean(self.rinse>=.050))

    def sample(self,xyz,rotation,load,dt,active):
        coords=self.cells@rotation.T+xyz
        x,y,z=coords.T
        if active=="wash" and self.previous is not None:
            # Relative motion in the plane of the brush. Both shoes translate only in y.
            travel=np.hypot(x-self.previous[:,0],z-self.previous[:,2])
            possible=(abs(x-self.rail[0])<=LENGTH)&(abs(z-RAIL[2])<=BRUSH_RADIUS)
            for i,f in enumerate(load):
                if 1.<=f<=8.:
                    self.wash[i,possible]+=travel[possible]
        if active=="rinse":
            # Omit the region obscured by the gripper and assume symmetric fans.
            shield=(abs(self.cells[:,0])<.035)&(self.cells[:,2]>self.r-.04)
            self.rinse[(abs(x-self.nozzle[0])<=.124)&(abs(z-RINSE[2])<=.016)&(abs(y)<.070)&~shield]+=dt
        self.previous=coords


def phase(t,when):
    for key,label in (("lift","Pick up"),("wash","Enter basin"),("wash_end","wash"),
                      ("rinse","Reposition"),("drain","rinse"),("drain_end","Drain"),
                      ("lower","Transfer"),("release","Place")):
        if t<when[key]:
            return label
    return "Release" if t<when["release"]+.45+when.get("jaw_wait",0.) else "Retreat"


def range_image(sensor,m,v):
    """Keep purely illustrative flow geometry out of the physical range measurement."""
    ids=[m.geom(f"fan{s}").id for s in (-1,1)]
    original=m.geom_rgba[ids,3].copy()
    try:
        m.geom_rgba[ids,3]=0.
        return sensor.read(m,v)
    finally:
        m.geom_rgba[ids,3]=original


def observe(sensor,m,v,source,other,radius=None):
    """Measure the occupied tray and veto a blocked receiving slot."""
    errors=[]
    for _ in range(2):
        z=range_image(sensor,m,v)
        points=sensor.cam.cloud(z)
        try:
            appliance_view.empty(points,other)
            item=appliance_view.disc(points,source)
            if radius is not None and (radius!=item["radius"] or
                    abs(item["dx"])>.015 or abs(item["dy"])>.008):
                raise appliance_view.Missing("placement")
            return dict(**item,frame_sha256=digest(z.tobytes())),errors
        except appliance_view.Missing as err:
            errors.append(str(err))
    return None,errors


def solve(c,row,capture=None):
    setup=build(c)
    if c.get("rail_only"):
        from .rail_mode import scope
        with scope(setup[1]) as info:
            motion(c,row,capture,*setup)
        row["metrics"].update(info)
    else:
        motion(c,row,capture,*setup)


def motion(c,row,capture,b,m,v,xml,path,when):
    row["assets_sha256"]=digest(xml.encode())
    servo=instruments.loop(b,m,v,c)
    mon=Monitor(b,m,v,servo)
    plate=v.body("dish")
    checks={}
    observer=None
    if c.get("narrowphase"):
        from .witness import Witness
        observer=Witness(m,v,c,checks)
    directions=None
    if c.get("direction_check"):
        if not (observer and c.get("check_brush") and c.get("measure_rim")):
            raise ValueError("Missing wet contact observers")
        from .normal_load import Directions
        directions=Directions(m,v,observer,checks)
    windows=None
    if c.get("release_speed"):
        from .witness import Windows
        windows=Windows(m,v,checks)
    guides=mon.center_recorder(checks)
    trace=None
    if c.get("release_trace"):
        from .series import Release
        trace=Release(v,mon.audit,checks)
    live=c.get("inspect",False)
    sensor=None
    if live:
        command={k:c[k] for k in ("lip","cycles","tray_drop","top_gap","descent","inspect","sidebar")}
        command.update({k:c[k] for k in ("rail_shift","rinse_shift","stow_down","valve_pre","jaw_wait",
                                          "valve_lead") if k in c})
        if c["mode"]=="A":
            sensor=depth.Synthetic(CAMERA,c["seed"],blind=c.get("blind",0))
            seen,errors=observe(sensor,m,v,DIRTY,drain_tray(command))
            checks.update(start=seen,start_faults=errors)
            row["retries"]=int(bool(errors))
            if seen is None:
                row.update(outcome="fail",cause="perception",events=["initial_veto"],
                    event_s={"initial_veto":0.},metrics=dict(**checks,duration_s=0.))
                return
            command.update(pickup=[seen["dx"],seen["dy"]],radius=seen["radius"])
        else:
            command.update(pickup=plate.xpos[:2]-DIRTY[:2],radius=c["radius"])
        path,when=trajectory(command)
        checks.update(center_error_mm=np.linalg.norm(plate.xpos[:2]-DIRTY[:2]-command["pickup"])*1000,
                      chosen_radius=command["radius"])
    else:
        command=c
    contact=getattr(servo,"sensor",None)
    close=path.t[1]+.05
    start=path.t[2]
    if c.get("jaw_wait"):
        from .rack import schedule
        checks["jaw_schedule"]={"wash":schedule(c,close,start,when["release"],path.t[-3])}
    lost=lost_button=late_button=0.
    max_loss=max_miss=0.
    tcp=v.site("btcp").xpos
    pads={m.geom("b"+k+"pad").id for k in "lr"}
    item=m.geom("ceramic").id
    shoes={m.geom(f"rail{s}").id:i for i,s in enumerate((1,-1))}
    target={m.geom("dryv"+str(s)).id for s in (1,-1)}
    support=None
    if c.get("measure_rim"):
        from .rim import Support
        support=Support(m,v,c,checks,target)
    withdrawal=None
    if c.get("withdrawal"):
        from .withdraw import Withdrawal
        if support is None or not directions:
            raise ValueError("Withdrawal requires the complete wet contact checks")
        withdrawal=Withdrawal(support,when["release"],path.t[-3],path.duration)
    allowed={(p,item) for p in pads}
    valve=c.get("valve",False)
    flow_samples=rinse_samples=0
    peak_button=peak_press=late_press=0.
    open_flow=not valve
    if valve:
        button=m.geom("button").id
        joints=v.joint("stem")
        left={m.geom("a"+k+"pad").id for k in "lr"}
        allowed.update((p,button) for p in left)
        stream=valve_motion(command,when)
        fans=[m.geom(f"fan{s}") for s in (1,-1)]
    radius=c["radius"]
    seen=Exposure(radius,c)
    corridor=c.get("station_check")
    if corridor:
        rail_edge=stations(c)[0][0]-LENGTH-BRUSH_RADIUS
        plate_geom=v.geom("ceramic")
        half=c["thickness"]/2
        margins=[1.,1.,1.]
        ticks=[0,0]
    now=None
    n=round(.005/b.dt)
    wrench=np.zeros(6)
    grip=landed=False
    peaks=np.zeros(2)
    fast=np.zeros(2)
    peak_t=np.zeros(2)
    record=c.get("brush_record",False)
    if record:
        history=np.zeros((round(path.duration/b.dt),2))
        strike=np.zeros((2,4))
        rails=[v.joint(f"rail{k}") for k in (1,-1)]
        object_joint=v.joint("plate")
    relative=np.zeros(3)
    slip_at=0.
    slip_pose=np.zeros(3)
    lift=slip=peak_tilt=impact=0.
    frame=0
    contact_samples=np.zeros(2)
    level_samples=np.zeros(2)
    wet=0
    gap=0
    peak_descent=0.
    peak_drain=0
    stage=None
    first_other=None
    def brush_forces():
        forces=np.zeros(2)
        for j,(a,g) in enumerate(v.contact.geom):
            if a==item or g==item:
                other=g if a==item else a
                if other in shoes:
                    mj.mj_contactForce(m,v,j,wrench)
                    forces[shoes[other]]+=wrench[0]
        return forces
    from .wrist_load import on_path
    steps=round(path.duration/b.dt)
    wrist=on_path(servo,c,steps,lambda t:phase(t,when))
    voltage=None
    if capture and c.get("voltage_view"):
        from .wrist_drive import DemandWindow
        voltage=DemandWindow(wrist,c["voltage_view"])
    for i in range(steps):
        t=i*b.dt
        if t+1e-7>=servo.next:
            xyz=path.at(t)[0]
            override=()
            if close<=t<when["release"]:
                force=-min(1.,.15+(t-close)/.22)*b.d.squeeze
                override=(None,None,force,force)
            drive=instruments.Jaws(.032,1200.,12.,override)
            spare=stream.at(t)[0] if valve else standby(c,PARK)
            servo.drive([spare,[*xyz,0,0,0]],close=drive)
            if contact:
                lost=lost+.005 if start<=t<when["release"] and contact.contacts("b")<2 else 0.
                rinsing=when["rinse"]<=t<when["drain"]
                lost_button=lost_button+.005 if rinsing and contact.contacts("a")==0 else 0.
                late_button=late_button+.005 if t>=when["drain"]+1.05 and contact.contacts("a") else 0.
                max_loss=max(max_loss,lost)
                max_miss=max(max_miss,lost_button)
                if servo.stale or max(lost,lost_button,late_button)>=.060-1e-8:
                    reason="timeout" if servo.stale else "grip_abort" if lost>.05 else "valve_abort"
                    if wrist and wrist.n:
                        wrist.finish(checks,mon)
                    row.update(outcome="fail",cause="control",events=[reason],event_s={reason:t},
                        metrics=dict(**checks,**servo.metrics(),duration_s=t,stage=phase(t,when),
                        prior_flags=mon.events,grip_loss_ms=max_loss*1000,valve_loss_ms=max_miss*1000))
                    return
        incoming=abs(v.joint("plate").qvel[2])
        if guides:
            guides.before()
        if observer:
            observer.before()
        if wrist and wrist.drive:
            wrist.drive.update(i)
        mj.mj_step(m,v)
        if wrist:
            wrist.sample()
        if observer:
            observer.observe(t,mon)
        if directions is not None:
            directions.observe(t,mon)
        if windows:
            windows.update(t+b.dt,when["release"])
        if guides:
            guides.observe(t)
        if trace:
            trace.observe(t,when["release"])
        if support:
            support.observe(t,when)
        if withdrawal:
            withdrawal.observe(i)
        if corridor and when["lift"]<t<when["lower"]:
            x,_,z=plate_geom.xpos
            axis=plate.xmat.reshape(3,3)[:,1] if c.get("narrowphase")=="polygon" else plate_geom.xmat.reshape(3,3)[:,2]
            if z-projection(radius,half,axis[2])<.813:
                width=projection(radius,half,axis[0])
                margins[0]=min(margins[0],x-width-.277)
                margins[1]=min(margins[1],.853-x-width)
                is_rinse=t>.5*(when["wash_end"]+when["rinse"])
                ticks[int(is_rinse)]+=1
                if is_rinse:
                    margins[2]=min(margins[2],rail_edge-x-width)
        if t>=when["lower"] and not landed:
            if any((a==item and g in target) or (g==item and a in target) for a,g in v.contact.geom):
                landed=True
                impact=incoming
        if live:
            peak_descent=max(peak_descent,-min(v.qvel[servo.dof[::6]]))
        elif start<t<when["release"]:
            peak_descent=max(peak_descent,-v.joint("blift").qvel[0])
        if valve:
            press=joints.qpos[0]
            peak_press=max(peak_press,press)
            open_flow=press>=.003
            if t>=when["drain"]+1.:
                late_press=max(late_press,press)
            button_load=0.
            if when["rinse"]-4.8-c.get("valve_lead",0.)<=t<=when["drain"]+4.4:
                for j,(a,g) in enumerate(v.contact.geom):
                    if button in (a,g):
                        mj.mj_contactForce(m,v,j,wrench)
                        button_load+=wrench[0]
            peak_button=max(peak_button,button_load)
        loads=brush_forces()
        if c.get("check_brush") and max(loads)>15.:
            observer.brush(t,loads)
        if record:
            history[i]=loads
            for k in np.where(loads>fast)[0]:
                strike[k]=[rails[k].qpos[0],rails[k].qvel[0],object_joint.qpos[1],object_joint.qvel[2]]
        peak_t[loads>fast]=t
        fast=np.maximum(fast,loads)
        if i%n:
            continue
        if v.time<t or not np.all(np.isfinite(v.qpos)):
            row.update(outcome="fail",cause="simulation",events=["solver"],metrics=dict(instability_s=t))
            return
        stage=phase(t,when)
        pairs=mon.sample(t,n*b.dt,allowed)
        if b.remote:
            from .package import mast_gap
            clearance=1000*mast_gap(v.joint("ashoulder").qpos[0])
            if clearance<checks.get("mast_mm",1.e6):
                checks.update(mast_mm=float(clearance),mast_s=float(t))
            mon.flag("mast",clearance<5.)
        if corridor:
            mon.flag("corridor",min(margins)<.008)
        forces=np.zeros(2)
        others=set()
        held=set()
        for j,(a,g) in enumerate(pairs):
            if a!=item and g!=item:
                continue
            other=a if g==item else g
            if other in shoes:
                mj.mj_contactForce(m,v,j,wrench)
                forces[shoes[other]]+=wrench[0]
            elif other in pads:
                held.add(other)
            else:
                others.add(other)
        rot=plate.xmat.reshape(3,3)
        xyz=plate.xpos
        seated=bool(others&target)
        tilt=math.degrees(math.acos(min(1.,abs(rot[1,1]))))
        peak_tilt=max(peak_tilt,tilt)
        mon.flag("tilt",peak_tilt>10)
        if start-.10<=t<=start:
            grip|=len(held)==2
            now=rot.T@(tcp-xyz)
        elif start<t<when["release"]:
            mon.flag("grip",len(held)!=2,.05)
            relative=rot.T@(tcp-xyz)-now
            if np.linalg.norm(relative)>slip:
                slip=np.linalg.norm(relative)
                slip_pose=relative.copy()
                slip_at=t
            mon.flag("slip",slip>.010)
            if when["lift"]<=t<when["lift"]+.05:
                lift=max(lift,xyz[2]-radius-DIRTY[2])
            if when["lift"]<=t<when["lower"]:
                mon.flag("support",bool(others))
                if others and first_other is None:
                    first_other=[m.geom(tag).name for tag in sorted(others)]
        peaks=np.maximum(peaks,forces)
        mon.flag("brush_peak",max(np.max(peaks),np.max(fast))>15)
        if stage=="wash":
            level_samples+=(forces>=1)&(forces<=8)
            contact_samples+=forces>0.
            wet+=1
        if stage=="rinse":
            rinse_samples+=1
            flow_samples+=int(open_flow)
        if stage=="wash" or (stage=="rinse" and open_flow):
            seen.sample(xyz,rot,forces,n*b.dt,stage)
        if stage=="Drain":
            peak_drain=max(peak_drain,abs(v.joint("plate").qvel[2]))
        if path.duration-.25<t:
            delta=abs(xyz-drain_tray(c)-[0,0,radius])
            if c.get("signed_center"):
                checks.update(signed_mm=(xyz-drain_tray(c)-[0,0,radius])*1000.,
                              signed_s=t)
            clearance=np.linalg.norm(tcp-xyz)-radius
            gap+=int(not seated)
            mon.flag("placement",not seated or tilt>6 or np.any(delta>[.015,.008,.006]))
            mon.flag("retreat",bool(held) or clearance<.08)
        if capture and t+1e-6>=frame/capture.fps:
            from .film import camera
            brush,covered=seen.score()
            if valve:
                for fan in fans:
                    fan.rgba[3]=.22 if open_flow else 0.
            control=valve and when["rinse"]-4.5-c.get("valve_lead",0.)<t<when["drain"]+1.3
            inset=camera([.284,.26,.678],.50,305,-12) if control else camera(xyz,.62,179,-34)
            cams=[camera((.485,0,.835),1.98,129,-30),inset]
            labels=[("Front rail","front","N",15),("Back rail","rear","N",15)]
            if control:
                labels=[("Valve travel","valve_mm","mm",None),("Rinse open","open","",None)]
            values=dict(open=int(open_flow),valve_mm=joints.qpos[0]*1000 if valve else 0.,
                        front=forces[0],rear=forces[1],wash=min(brush)*100,rinse=covered*100,
                        slip=slip*1000,x=xyz[0],y=xyz[1],z=xyz[2])
            labels.extend([("Brush proxy","wash","%",None),("Rinse proxy","rinse","%",None)])
            if c.get("drive_view"):
                values.update(slider=checks["jaw_drive"]["b"]["slider_mm_s"],
                              brush_max=max(np.max(peaks),np.max(fast)))
                labels=[("Peak rail","brush_max","N",15),("Peak slide","slider","mm/s",40),
                        ("Plate drift","slip","mm",10),labels[-1]]
            if voltage is not None:
                values.update(voltage.read())
                labels=[("A pitch request","request_pct","%",79),("Applied at peak","held_pct","%",79),
                        ("Clipped total","clip_ms","ms",0),("Plate drift","slip","mm",10)]
                if control:
                    labels[-1]=("Valve travel","valve_mm","mm",None)
            capture.frame(m,v,t,values,cams,labels,stage.capitalize())
            frame+=1
    if corridor:
        checks.update(corridor_mm=1000*np.asarray(margins),low_ticks=ticks)
        mon.flag("corridor",min(ticks)==0)
    if record:
        checks.update(rail_at_peak=1000*strike,**brush_transient(history,b.dt))
    if live:
        checks.update(grip_loss_ms=max_loss*1000,valve_loss_ms=max_miss*1000)
        mon.flag("budget",path.duration>60.)
    if sensor:
        measured,errors=observe(sensor,m,v,drain_tray(command),DIRTY,command["radius"])
        checks.update(end=measured,end_faults=errors)
        row["retries"]+=int(bool(errors))
        mon.flag("unverified",measured is None)
    if valve:
        mon.flag("flow",flow_samples<.99*rinse_samples)
        mon.flag("closed",late_press>.0005)
        mon.flag("button_peak",peak_button>15)
    if c.get("descent"):
        mon.flag("descent",peak_descent>.12)
    ratio=2*b.d.squeeze*c["mu"]/(c["mass"]*9.81)
    if support:
        support.finish(mon)
    if withdrawal:
        withdrawal.finish(mon,checks)
    if wrist:
        wrist.finish(checks,mon)
    brush,covered=seen.score()
    for k,flag in (("acquire",not grip),("lift",lift<.13),("wash",min(brush)<.75),
                   ("rinse",covered<.8),("drain",peak_drain>.02),("impact",not landed or impact>.12),
                   ("retention",ratio<1.5)):
        mon.flag(k,flag)
    mon.finish(row,dict(**checks,valve=valve,flow=flow_samples/max(1,rinse_samples),peak_press_mm=peak_press*1000,
               late_press_mm=late_press*1000,button_N=peak_button,acquired=grip,lift_mm=lift*1000,slip_mm=slip*1000,peak_tilt_deg=peak_tilt,
               impact_mps=impact,tilt_deg=tilt,placed=seated,final_mm=delta*1000,
               placement_gap_samples=gap,retreat_mm=clearance*1000,grip_ratio=ratio,
               wash=brush,rinse=covered,brush_peak_N=np.maximum(peaks,fast),
               brush_sampled_N=peaks,brush_peak_s=peak_t,slip_s=slip_at,slip_vector_mm=slip_pose*1000,brush_contact=contact_samples/max(1,wet),
               pressure_fraction=level_samples/max(1,wet),drain_mps=peak_drain,descent_mps=peak_descent,unintended=first_other,
               duration_s=path.duration,cell_count=len(seen.cells)))
    if "contact_geometry" in mon.events or "wrong_normal" in mon.events:
        row["cause"]="simulation"


def brush_transient(history,dt):
    """Incidence, time over limit and peak moving-average force (normal load)."""
    h=np.asarray(history)
    ticks=round(.005/dt)
    if not np.isclose(ticks*dt,.005) or len(h)<ticks:
        raise ValueError("Need an integral number of steps per 5 ms")
    integral=np.vstack([np.zeros(h.shape[1]),np.cumsum(h,axis=0)])
    window=(integral[ticks:]-integral[:-ticks])/ticks
    return dict(brush_window_N=window.max(axis=0),brush_hot_ms=1000*dt*(h>15).sum(axis=0),
                brush_over_Ns=dt*np.maximum(0.,h-15.).sum(axis=0))
