"""Two-hand acquisition of a free upright floor tool, physical trigger and parking."""
import math

import mujoco as mj
import numpy as np

from . import floor, instruments, depth, register
from .ledger import digest
from .machine import DARK, GREEN, vec
from .monitor import Monitor
from .path import Path


def aperture_change(opening,closed):
    """One count is 0.1 mm. Even-length medians can lie on a half count."""
    counts=lambda a: int(round(2*np.median(np.rint(np.asarray(a)*1e4))))
    return (counts(opening)-counts(closed))/20.


def probe_ready(opening,contacts):
    if len(opening)<19 or len(opening)!=len(contacts):
        return False
    return np.mean(contacts)>=.9 and np.ptp(opening)<=.00040000001


def can_resample(opening,contacts):
    return (len(opening)==20 and len(contacts)==20 and
            .8<=np.mean(contacts)<.9 and np.ptp(opening)<=.00040000001)


def in_window(tick,end,dt):
    last=round(end/dt)
    return last-round(.10/dt)<=tick<last


def resample(station):
    """Continue holding at low effort. Only the still-future motion shifts."""
    other=Stand(dict(station.c,probe_s=station.c["probe_s"]+.20))
    for name in ("offset","hands","stroke","observed_height"):
        if hasattr(station,name):
            setattr(other,name,getattr(station,name))
    return other


class Stand:
    def __init__(self,c):
        self.c=c
        self.offset=None
        self.base=c.get("dock_x",.19)
        self.angle=c.get("park_angle",.02 if c["rail"] else .13)
        self.operating=c.get("angle",floor.ANGLE)
        self.trigger=c["tool"]!="swiffer"
        self.tempo=c.get("tempo",2.)
        self.close=2.32
        self.probe=c.get("probe_force",0.) if self.trigger else 0.
        self.sample_end=self.close+c.get("probe_s",.65)
        self.wait=c.get("jaw_wait",0.)
        self.start=2.90+(self.sample_end-self.close if self.probe else self.wait)
        self.enter=self.start+c.get("tilt_time",4.7)
        self.exit=self.enter+floor.STROKE.duration*self.tempo
        self.restore=self.exit+c.get("align_time",3.)
        self.upright=self.restore+self.enter-self.start
        self.release=self.upright+.5
        self.duration=self.release+4.05+self.wait+c.get("park_extra",0.)
        # x, y, pitch, yaw, downward bias, base x, approach distance
        park=[floor.START,0,self.angle,0,0,self.base]
        held=[floor.START,0,self.operating,0,0,0.]
        self.pre=Path([[0,*park,.09],[1.,*park,.09],[2.23,*park,0.],
                       [self.start,*park,0.],[self.enter,*held,0.]])
        self.post=Path([[self.exit,floor.START,.046,self.operating,.33,c.get("down",0),0.,0.],
                        [self.restore,*held,0.],[self.upright,*park,0.],
                        [self.release+.37+self.wait,*park,0.],[self.release+1.85+self.wait,*park,.09],
                        [self.duration,*park,.09]])

    def pose(self,path,t):
        (x,y,a,yaw,pressure,base,dist),vel=path.at(t)
        poses=[]
        for s in self.hands:
            along=s*math.sin(a)-dist*math.cos(a)
            poses.append([x+along*math.cos(yaw),y+along*math.sin(yaw),
                          floor.NECK+s*math.cos(a)+dist*math.sin(a)-pressure,yaw,a,0])
        return poses,base,vel[5],(x,y,yaw)

    def reset(self,hands,diameter):
        self.hands=hands
        poses=self.pose(self.pre,0)[0]
        for p in poses:
            p[0]-=self.base
        return poses,max(.064,diameter+.025)

    def fit(self,b,hands,diameter):
        b.start["tilt"]=self.angle
        if self.c["rail"]:
            s=sum(hands)/2
            x=floor.START+s*math.sin(self.angle)+(diameter/2+.012)*math.cos(self.angle)
            z=floor.NECK+s*math.cos(self.angle)-(diameter/2+.012)*math.sin(self.angle)
            if self.c.get("surveyed"):
                # The whole stationary stand is displaced relative to the
                # homed robot, never attached to the moving tool.
                dx,dy,yaw=self.c["park_shift"]
                x+=self.c.get("rail_gap",0.)
                def world(y):
                    return [floor.START+dx+(x-floor.START)*math.cos(yaw)-y*math.sin(yaw),
                            dy+(x-floor.START)*math.sin(yaw)+y*math.cos(yaw),z]
                post=world(.398)
                if "heel_gap" in self.c:
                    back=floor.TOOLS[self.c["tool"]][5]+.011+self.c["heel_gap"]+.009
                    center=[floor.START+dx-back*math.cos(yaw),dy-back*math.sin(yaw),.014]
                    b.bodies.append(f"""
                      <geom type="box" name="heel" size=".009 .021 .014" euler="0 0 {yaw}"
                            pos="{vec(center)}" rgba=".91 .68 .19 1" friction=".45 .002 .0001"/>""")
                b.bodies.append(f"""
                  <geom type="capsule" name="stand" size=".012" fromto="{vec(world(-.054)+world(.395))}" rgba="{GREEN}"/>
                  <geom type="box" name="post" size=".017 .017 {z/2}" pos="{vec([*post[:2],z/2])}" rgba="{DARK}"/>""")
                return
            b.bodies.append(f"""
              <geom type="capsule" name="stand" size=".012" fromto="{x} -.054 {z} {x} .395 {z}" rgba="{GREEN}"/>
              <geom type="box" name="post" size=".017 .017 {z/2}" pos="{x} .398 {z/2}" rgba="{DARK}"/>""")

    def trigger_geometry(self,hands,diameter):
        if not self.trigger:
            return ""
        # Depressed by the upper pad. The spring opens it on withdrawal.
        return f"""
             <body name="lever" pos="0 {diameter/2+.0015} {hands[0]+self.c.get('button_offset',0)}">
               <joint name="trigger" type="slide" axis="0 -1 0" range="0 .0032" solreflimit=".003 1"
                      stiffness="{self.c.get('trigger_k',1450.)}" damping="2" frictionloss=".05"/>
               <geom name="trigger" type="box" mass=".009" size=".010 .0015 .020"
                     rgba=".97 .81 .15 1" priority="3" friction=".70 .002 .0001"/>
             </body>
             """

    def phase(self,t):
        if t<self.close:
            return "Approach"
        if t<self.start:
            return "Pinch"
        if t<self.enter:
            return "Lower handle"
        if t<self.exit:
            s=(t-self.enter)/self.tempo
            return "Push" if s<2.2 else "Reverse" if s<3.22 else "Turn" if s<4.62 else "Return"
        if t<self.restore:
            return "Line up"
        if t<self.release:
            return "Park"
        return "Release" if t<self.release+.37+self.wait else "Retreat" if t<self.release+1.85+self.wait else "Settling"

    def command(self,t):
        if t<self.enter:
            poses,x,v,head=self.pose(self.pre,t)
        elif t<self.exit:
            poses,x,v,head=self.stroke(t-self.enter)
        else:
            poses,x,v,head=self.pose(self.post,t)
        lift_at=self.release+self.c.get("unload_delay",0.)
        if self.c.get("stand_down") and self.start<=t<=lift_at:
            u=min(1.,max(0.,min(t-self.start,self.release-t)/.65))
            bias=self.c["stand_down"]*u*u*(3-2*u)
            if t>=self.exit:
                bias+=self.c.get("align_down",0.)*math.sin(math.pi*min(1.,(t-self.exit)/(self.restore-self.exit)))**2
            if t>=self.exit and self.c.get("park_down"):
                bias+=self.c["park_down"]*u*u*(3-2*u)*min(1.,(t-self.exit)/.85)
            height=poses[0][2]-self.hands[0]*math.cos(poses[0][4])
            if t<self.enter+.6*self.tempo or t>=self.exit:
                dz=bias if t>self.release else max(0.,height-floor.NECK+bias)
                poses=[[*p[:2],p[2]-dz,*p[3:]] for p in poses]
        if self.exit<t<self.restore and self.c.get("counter_yaw"):
            offset=self.c["counter_yaw"]*math.sin(math.pi*(t-self.exit)/(self.restore-self.exit))**2
            for j,(p,slot) in enumerate(zip(poses,self.hands)):
                yaw=p[3]-offset
                reach=math.sin(p[4])*slot
                poses[j]=[head[0]+reach*math.cos(yaw),head[1]+reach*math.sin(yaw),p[2],yaw,p[4],0.]
        if self.offset is not None:
            # Align at the tool before approach, then blend back into the
            # common work coordinates. Return to the measured parking mark.
            if t<self.enter:
                w=min(1.,max(0.,min((t-.10)/.88,(self.enter-t)/(self.enter-self.start))))
            else:
                w=min(1.,max(0.,(t-self.restore)/(self.upright-self.restore)))
            w=w*w*(3.-2.*w)
            dx,dy,da=[a*w for a in self.offset]
            if w:
                a,b=math.cos(da),math.sin(da)
                poses=[[floor.START+dx+a*(p[0]-floor.START)-b*p[1],dy+a*p[1]+b*(p[0]-floor.START),
                        p[2],p[3]+da,*p[4:]] for p in poses]
            head=(head[0]+dx,head[1]+dy,head[2]+da)
        if self.c.get("departure") and self.start<=t<=self.upright:
            # Leave the heel of the cradle before applying sustained drag.
            # Blend out before the first reversal and back in on return.
            extra=self.c["departure"]+(self.offset[0] if self.offset is not None else 0.)
            if t<self.enter:
                blend=(t-self.start)/(self.enter-self.start)
            elif t<self.exit:
                phase=(t-self.enter)/self.tempo
                blend=max(0.,min(1.,max((2.2-phase)/1.6,(phase-4.62)/1.63)))
            elif t<self.restore:
                blend=1.
            else:
                blend=(self.upright-t)/(self.upright-self.restore)
            d=extra*blend**3*(10.-15.*blend+6.*blend**2)
            poses=[[p[0]+d,*p[1:]] for p in poses]
            head=(head[0]+d,*head[1:])
        return poses,x,v,head


def box_axes(a,b,ha,hb):
    """Largest separating-axis projection in metres, not Euclidean distance."""
    A=a.xmat.reshape(3,3).T
    B=b.xmat.reshape(3,3).T
    normals=np.concatenate([A,B,np.cross(A[:,None,:],B[None,:,:]).reshape(9,3)])
    norms=np.linalg.norm(normals,axis=1)
    keep=norms>1e-8
    normals=normals[keep]/norms[keep,None]
    radii=abs(normals@A.T)@ha + abs(normals@B.T)@hb
    return float(np.max(abs(normals@(a.xpos-b.xpos))-radii))


def build(c):
    station=Stand(c)
    b,m,v,xml,station.stroke=floor.prepare(c,station)
    return b,m,v,xml,station


def solve(c,row,capture=None):
    b,m,v,xml,s=build(c)
    row["assets_sha256"]=digest(xml.encode())
    servo=instruments.loop(b,m,v,c,s.base)
    mode=c.get("mode","M")
    if mode in ("E","A") and not c.get("instrument"):
        raise ValueError("E and A require the sensor loop")
    offsets=c.get("park_shift",[0.,0.,0.])
    checks={}
    if mode=="A":
        sensor=depth.Synthetic(register.FLOOR,c["seed"],blind=c.get("blind",0))
        shape=floor.TOOLS[c["tool"]]
        known=(c.get("marked_diameter",shape[2]),shape[5]+.011)
        guard=c.get("check_route",False)
        est,faults=register.observe(sensor,m,v,*known,stop=s.angle,outline=guard,
                                    route=checks if guard else None)
        checks.update(start_observations=sensor.count,start_faults=faults)
        row["retries"]=int(bool(faults))
        if est is None or math.hypot(est.x-floor.START,est.y)>.037 or abs(est.yaw)>.10:
            row.update(outcome="fail",cause="perception",events=["unregistered"],
                       event_s={"unregistered":0.},metrics=dict(**checks,travel_s=0.))
            return
        if guard:
            if not register.permit(c["tool"],checks["profile"]):
                row.update(outcome="fail",cause="planning",events=["surface_abort"],
                           event_s={"surface_abort":0.},metrics=dict(**checks,travel_s=0.))
                return
            s.observed_height=0. if checks["profile"]=="level" else .004
        s.offset=[est.x-floor.START,est.y,est.yaw]
        checks.update(fit_mm=est.residual*1000,shaft_samples=est.points,
                      position_mm=math.hypot(s.offset[0]-offsets[0],s.offset[1]-offsets[1])*1000,
                      angle_deg=math.degrees(abs(s.offset[2]-offsets[2])),estimated=s.offset)
    elif "park_shift" in c:
        s.offset=offsets
    tactile=servo.sensor if mode in ("E","A") else None
    strip_count=strip_ok=0
    last_clear=0.
    grip_fault=0.
    measured_open=[]
    measured_shut=[]
    seat=[]
    trigger_early=trigger_late=0.
    fast_early=fast_late=0.
    pole_lean=head_lean=0.
    profiles=[]
    mon=Monitor(b,m,v,servo)
    if s.trigger:
        trigger=v.joint("trigger").qpos
    pole=v.body("pole")
    head=v.body("head")
    tube=m.geom("tube").id
    support=None
    if c.get("contact_record"):
        from .patch import Support
        support=Support(m,v,tube)
        checks["probe_detail"]=[]
    pairs_ok={(p,tube) for p in mon.pad}
    targets={tube}
    if s.trigger:
        targets.add(m.geom("trigger").id)
        pairs_ok.update((m.geom("b"+k+"pad").id,m.geom("trigger").id) for k in "lr")
    stations=[v.site(f"hold{j}").xpos for j in range(2)]
    tcp=[v.site(tag+"tcp").xpos for _,tag in b.arms]
    skids={m.geom(f"skid{i}").id for i in range(4)}
    ground={m.geom(name).id for name in ("floor","bevel","rug") if mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM,name)>=0}
    swivel=v.joint("swivel").qpos
    tilt=v.joint("tilt").qpos
    index=m.joint("floating").dofadr[0]
    drag=v.xfrc_applied[head.id]
    n=round(.005/b.dt)
    grip=False
    slip=worst=high=rev=turn=heading_error=final_err=settling=0.
    swivel_peak=peak_button=max_descent=0.
    count=pressed=carried=contact=frames=0
    loss=lost=0.
    zero=np.zeros((2,3))
    acquired=None
    previous=stations[0].copy()
    stages={}
    active=np.zeros_like(servo.rms)
    normals=[]
    wrench=np.zeros(6)
    peak_load=0.
    heel=m.geom("heel").id if "heel_gap" in c else None
    contact_N=0.
    heel_time=0.
    contact_s=None
    pre_clearance=projected=.20
    shell=m.geom("shell").id
    retry=c.get("resample",False)
    guides=mon.center_recorder(checks)
    hold=None
    if "park_request" in c:
        from .park_hold import Hold,request
        hold=Hold(mon,support,targets,trigger,checks,c)
    trace=None
    if c.get("release_trace"):
        from .series import Release
        trace=Release(v,mon.audit,checks,trigger if s.trigger else None)
    if "probe_cap" in c or (b.jaw_series and s.probe):
        if not s.probe or b.arms[0][1]!="b":
            raise ValueError("Probe requires upper hand B")
        checks.update(onset_s=None,onset_speed_mm_s=None,early_peak_s=None)
        if "probe_cap" in c:
            guides.audit.probe("b",c["probe_cap"])
    audit=None
    if c.get("wrist_audit"):
        from .wrist_load import Observer
        audit=Observer(servo,s,round((s.duration+(.20 if retry else 0.))/b.dt))
    close_view=capture is not None and c.get("switch_view")=="detail"
    if close_view:
        from .park_view import draw,relative
        if not trace or not hold or c["slow"]!=10:
            raise ValueError("Missing release measurements")
    window=None
    if capture and c.get("wrist_view"):
        from .wrist_load import FilmWindow
        window=FilmWindow(audit,c["wrist_view"])
    for i in range(round((s.duration+(.20 if retry else 0.))/b.dt)):
        if i>=round(s.duration/b.dt):
            break
        t=i*b.dt
        if t+1e-7>=servo.next:
            ref=s.command(t)
            drive=np.clip(1500*(.032-servo.gap()),-12.,12.)
            if tactile and s.start-.15<=t<s.release:
                closed=tactile.contacts()==4
                if t<s.start:
                    strip_count+=1
                    strip_ok+=int(closed)
                grip_fault=0. if closed else grip_fault+.005
                last_clear=max(last_clear,grip_fault)
                if t>=s.start and (strip_ok<.75*strip_count or grip_fault>=.060-1e-9):
                    # The reference is inhibited. Do not drive a partly held object
                    # out of its stand. Verification of braking dynamics is F7.
                    row.update(outcome="fail",cause="control",events=["contact_abort"],
                               event_s={"contact_abort":t},metrics=dict(**checks,**servo.metrics(),
                               contact_count=strip_ok,watch_count=strip_count,touch_loss_ms=grip_fault*1000,
                               travel_s=t,prior_flags=mon.events))
                    return
            if s.close<=t<s.release:
                drive=-min(1.,.15+(t-s.close)/.25)*b.d.squeeze
            if s.probe:
                if s.close<=t<s.release:
                    top=s.probe if t<s.sample_end else min(1.,.05+(t-s.sample_end)/.25)*b.d.squeeze
                    if hold:
                        top=request(top,c["park_request"],s.release-t)
                    drive=np.array([-top,-top,drive,drive])
                if s.release<=t<s.release+.18:
                    drive[2:]=-b.d.squeeze
                integer=c.get("integer_sample",False)
                sampling=in_window(i,s.sample_end,b.dt) if integer else s.sample_end-.10<=t<s.sample_end
                if sampling:
                    measured_open.append(sum(servo.gap()[:2]))
                    if guides:
                        guides.probe()
                    if support:
                        checks["probe_detail"].append(support.probe(t,mon.pad_alias,targets))
                    if c.get("settled_probe"):
                        if tactile:
                            signal=tactile.contacts("b")==2
                            fault=c.get("strip_fault")
                            if fault=="absent" or (len(seat)<3 and (fault=="repeated" or
                                    (fault=="once" and not checks.get("touch_retries")))):
                                signal=False
                            seat.append(signal)
                        else:
                            touched={mon.pad_alias.get(i,i) for i in v.contact.geom.ravel()}
                            seat.append(all(m.geom("b"+k+"pad").id in touched for k in "lr"))
                if c.get("settled_probe") and t>=s.sample_end and "seated" not in checks:
                    ready=probe_ready(measured_open,seat)
                    if integer:
                        checks.setdefault("touch_counts",[]).append([len(seat),int(sum(seat))])
                        ready=ready and len(seat)==20
                    if retry and can_resample(measured_open,seat):
                        retry=False
                        checks.update(touch_retries=1,first_contacts=np.mean(seat),
                                      first_span_mm=np.ptp(measured_open)*1000)
                        row["retries"]+=1
                        measured_open.clear()
                        seat.clear()
                        s=resample(s)
                        drive[:2]=-s.probe
                    else:
                        checks.update(seated=ready,probe_span_mm=np.ptp(measured_open)*1000,
                                      probe_contacts=np.mean(seat))
                    if "seated" in checks and not ready:
                        if b.jaw_series:
                            checks.update(prior_flags=mon.events,motor_flags=list(mon.audit.flags()))
                        row.update(outcome="fail",cause="control",events=["preload_abort"],
                                   event_s={"preload_abort":t},metrics=dict(**checks,**servo.metrics(),
                                   decision=False,early_fast_mm=fast_early*1000,travel_s=t,
                                   preload_gap_mm=np.median(measured_open)*1000))
                        return
                if s.start-.15<=t<s.start-.03:
                    measured_shut.append(sum(servo.gap()[:2]))
                if t>=s.start-.025 and "compress_mm" not in checks:
                    mm=1000*(np.median(measured_open)-np.median(measured_shut))
                    if tactile and c.get("settled_probe"):
                        mm=aperture_change(measured_open,measured_shut)
                    checks.update(compress_mm=mm,preload_gap_mm=np.median(measured_open)*1000,
                                  full_gap_mm=np.median(measured_shut)*1000)
                    if c.get("probe_only"):
                        accepted=.9<=mm<=4.0
                        mon.flag("trigger_abort",not accepted)
                        mon.flag("probe_margin",fast_early>=.0018)
                        mon.flag("activation",accepted and trigger[0]<.002)
                        mon.finish(row,dict(**checks,decision=accepted,early_mm=trigger_early*1000,
                                   early_fast_mm=fast_early*1000,travel_s=t,button_mm=trigger[0]*1000))
                        return
                    if tactile and c.get("check_trigger") and not .9<=mm<=4.0:
                        row.update(outcome="fail",cause="control",events=["trigger_abort"],
                                  event_s={"trigger_abort":t},metrics=dict(**checks,**servo.metrics(),travel_s=t))
                        return
            if c.get("local_gap") and not s.close<=t<s.release:
                override=(None,None,-b.d.squeeze,-b.d.squeeze) if s.probe and s.release<=t<s.release+.18 else ()
                drive=instruments.Jaws(.032,1500.,12.,override)
            servo.drive(*ref[:3],close=drive)
            if tactile and servo.stale:
                row.update(outcome="fail",cause="control",events=["timeout"],
                           event_s={"timeout":t},metrics=dict(**checks,**servo.metrics(),travel_s=t))
                return
        vx,vy=v.qvel[index:index+2]
        x,y,z=head.xpos
        factor=.72+.28*min(1.,max(0.,.5+(x-floor.SEAM)/.08))
        loading=c["resistance"]*factor/math.sqrt(vx*vx+vy*vy+c.get("regularization",.017)**2)
        on=z<floor.NECK+c.get("rise",.004)+.012
        drag[0],drag[1]=(-loading*vx,-loading*vy) if on else (0.,0.)
        drag[5]=-c.get("steering",.12)*math.tanh(v.qvel[index+5]*12) if on else 0.
        if guides:
            if "probe_cap" in c and t>=s.sample_end and t-b.dt<=s.sample_end:
                guides.audit.probe("b",.79)
            guides.before()
        if audit and audit.drive:
            audit.drive.update(i)
        mj.mj_step(m,v)
        if audit:
            audit.sample()
        if guides:
            guides.observe(t)
        if hold:
            hold.observe(t,s.release)
        if trace:
            trace.observe(t,s.release)
        if close_view:
            stamp=relative(i,s.release,b.dt)
            if stamp is not None:
                draw(capture,m,v,t,stamp,b.dt,trigger[0],trace.reader,c["park_request"])
        if s.probe and (c.get("probe_only") or c.get("fast_switch")):
            if t<s.sample_end:
                if "probe_cap" in c or b.jaw_series:
                    if trigger[0]>=.0001 and checks["onset_s"] is None:
                        checks.update(onset_s=t+b.dt,onset_speed_mm_s=-1000*guides.audit.readers[0].previous)
                    if trigger[0]>fast_early:
                        checks["early_peak_s"]=t+b.dt
                fast_early=max(fast_early,trigger[0])
            elif t>=s.release+.17:
                fast_late=max(fast_late,trigger[0])
        if i%n:
            continue
        if v.time<t or not np.all(np.isfinite(v.qpos)):
            row.update(outcome="fail",cause="simulation",events=["solver"],metrics=dict(instability_s=t))
            return
        pairs=mon.sample(t,n*b.dt,pairs_ok)
        if heel is not None:
            total=0.
            for j,(a,g) in enumerate(pairs):
                if heel in (a,g):
                    mj.mj_contactForce(m,v,j,wrench)
                    total+=wrench[0]
            contact_N=max(contact_N,total)
            if total>.01:
                heel_time+=n*b.dt
                contact_s=t if contact_s is None else contact_s
            if s.enter<=t<s.exit:
                pre_clearance=min(pre_clearance,mj.mj_geomDistance(m,v,shell,heel,.20,None))
                if c.get("project"):
                    projected=min(projected,box_axes(v.geom(shell),v.geom(heel),m.geom_size[shell],m.geom_size[heel]))
                    mon.flag("clearance",projected<.002)
                mon.flag("snag",total>.01)
            mon.flag("heel_load",total>30.)
        now={a for a,g in pairs if a in mon.pad and g in targets}
        touching=any((a in skids and g in ground) or (g in skids and a in ground) for a,g in pairs)
        local=np.array([pole.xmat.reshape(3,3).T@(a-h) for a,h in zip(tcp,stations)])
        x,y,z=head.xpos
        heading=math.atan2(head.xmat[3],head.xmat[0])
        error=math.hypot(x-ref[3][0],y-ref[3][1])
        move=np.linalg.norm(stations[0]-previous)/(n*b.dt)
        previous[:]=stations[0]
        button=trigger[0] if s.trigger else 0.
        peak_button=max(button,peak_button)
        if s.probe and (t<s.sample_end or t>=s.release+.17):
            if t<s.sample_end:
                trigger_early=max(trigger_early,button)
            else:
                trigger_late=max(trigger_late,button)
        if s.start-.12<=t<=s.start:
            grip|=len(now)==4
            zero=local
            acquired=max(np.linalg.norm(zero,axis=1))
        if s.start<=t<s.release:
            stage=stages.setdefault(s.phase(t),[0,0])
            stage[0]+=int(touching)
            stage[1]+=1
            contact+=int(touching)
            carried+=1
            loss=loss+n*b.dt if len(now)!=4 else 0.
            lost=max(lost,loss)
            swivel_peak=max(swivel_peak,abs(swivel[0]))
            drift=max(np.linalg.norm(local-zero,axis=1))
            slip=max(slip,drift)
            if support:
                support.sample(t,pairs,pole.xmat[2::3],drift)
            max_descent=max(max_descent,-min(v.qvel[servo.dof[::6]]))
            mon.flag("slip",slip>.010)
            mon.flag("grasp",loss>=.05-1e-7)
        if s.enter<=t<s.exit:
            u=(t-s.enter)/s.tempo
            count+=1
            active+=np.square(v.actuator_force[servo.ids])
            force=0.
            for j,(a,g) in enumerate(v.contact.geom):
                if (a in skids and g in ground) or (g in skids and a in ground):
                    mj.mj_contactForce(m,v,j,wrench)
                    force+=wrench[0]
            normals.append(force)
            peak_load=max(peak_load,math.hypot(drag[0],drag[1]))
            pressed+=int(button>=c.get("switch_on",.002))
            worst=max(worst,error)
            if u<2.6:
                high=max(high,x)
            elif u<4.0:
                rev=max(rev,high-x)
            if u>3.22:
                turn=max(turn,heading)
            heading_error=abs(heading-ref[3][2])
            final_err=error
            mon.flag("path",worst>.060)
        if c.get("check_lean") and t>=s.release:
            vertical=math.degrees(math.acos(np.clip(pole.xmat[8],-1.,1.)))
            roll=math.degrees(math.acos(np.clip(head.xmat[8],-1.,1.)))
            if i%round(.20/b.dt)==0:
                profiles.append([round(t,2),round(vertical,2),round(roll,2),round(heading,3)])
            pole_lean=max(pole_lean,vertical)
            head_lean=max(head_lean,roll)
            mon.flag("fall",vertical>12. or roll>5.)
        if t>=s.duration-.5:
            settling=max(settling,move)
            mon.flag("on",button>.0005)
            mon.flag("release",bool(now) or min(np.linalg.norm(local,axis=1))<.07)
            error=math.hypot(x-floor.START-offsets[0],y-offsets[1])
            mon.flag("park",error>.030 or abs(heading-offsets[2])>math.radians(10) or abs(tilt[0]-s.angle)>.04)
        if capture and not close_view and t+1e-7>=frames/capture.fps:
            from .film import camera
            cams=[camera((.49,0,.58),2.26,121,-21),camera(stations[0],.48,126,-14)]
            stored=t>=s.upright and c.get("check_lean")
            if c.get("switch_view")=="full":
                cams[1]=camera(v.geom("trigger").xpos,.39,171.,-9.)
            elif stored:
                cams[1]=camera((floor.START+offsets[0]-.035,offsets[1],.043),.425,56,-40)
            if window:
                if t<s.release:
                    cams[1]=camera(stations[0],.48,126,-14)
                values,fields=window.read()
                capture.frame(m,v,t,values,cams,fields,s.phase(t))
                frames+=1
                continue
            capture.frame(m,v,t,dict(slip_mm=slip*1000,wrist_Nm=mon.max_moment,
                        error_mm=error*1000,trigger=button*1000,grip=len(now),x=x,y=y,
                        mark_mm=math.hypot(x-floor.START-offsets[0],y-offsets[1])*1000,
                        shaft_deg=math.degrees(math.acos(np.clip(pole.xmat[8],-1.,1.))),
                        pitch=tilt[0],yaw=heading,tip_mm=mon.margin*1000),cams,
                [("Grip drift","slip_mm","mm",10),("Peak wrist","wrist_Nm","Nm",None),
                 ("Mark offset","mark_mm","mm",30) if stored else ("Head error","error_mm","mm",60),
                 ("Shaft lean","shaft_deg","deg",12) if stored else
                 ("Trigger travel","trigger","mm",None) if s.trigger else ("Pads touching","grip","",None)],s.phase(t))
            frames+=1
    if heel is not None:
        if c.get("project"):
            checks.update(axis_gap_mm=projected*1000)
        checks.update(heel_N=contact_N,heel_contact_s=heel_time,first_heel_s=contact_s,
                      running_clearance_mm=pre_clearance*1000)
    if c.get("check_lean"):
        checks.update(pole_lean_deg=pole_lean,head_lean_deg=head_lean,posture=profiles)
    if s.probe and c.get("fast_switch"):
        checks.update(early_fast_mm=fast_early*1000,late_fast_mm=fast_late*1000)
        mon.flag("switch_margin",max(fast_early,fast_late)>=.0018)
    if s.probe:
        checks.update(early_mm=trigger_early*1000,late_mm=trigger_late*1000)
        mon.flag("switch_order",max(trigger_early,trigger_late)>=c.get("switch_on",.002))
    if tactile:
        checks.update(contact_count=strip_ok,watch_count=strip_count,touch_loss_ms=last_clear*1000)
    if mode=="A":
        before=sensor.count
        est,faults=register.observe(sensor,m,v,*known,stop=s.angle,outline=guard)
        checks.update(end_observations=sensor.count-before,end_faults=faults)
        row["retries"]+=int(bool(faults))
        accepted=False
        if est:
            disp=math.hypot(est.x-floor.START-s.offset[0],est.y-s.offset[1])
            yaw=abs(est.yaw-s.offset[2])
            checks.update(verified_mm=disp*1000,verified_deg=math.degrees(yaw),verified_slope=est.slope)
            accepted=disp<=.030 and yaw<=math.radians(10) and abs(est.slope-s.angle)<.04
        checks["accepted"]=accepted
        mon.flag("unverified",not accepted)
    rms=np.sqrt(active/count).reshape(-1,6).max(axis=0)
    active_ratio=rms/b.d.continuous
    if c.get("continuous"):
        mon.flag("stroke_duty",max(active_ratio)>1.)
    speed=max(servo.speed/servo.max_speed)
    if c.get("check_descent"):
        mon.flag("descent",max_descent>.12)
    for key,flag in (("acquire",not grip or acquired>.01),("speed",speed>1),
                     ("ground",contact/carried<.98),("stroke",high<floor.SEAM+.06 or rev<.05),
                     ("turn",turn<math.radians(10)),("return",final_err>.04),
                     ("heading",heading_error>math.radians(10)),("settling",settling>.020),
                     ("swivel_stop",swivel_peak>=1.2-math.radians(3)),
                     ("trigger",s.trigger and pressed/count<.99)):
        mon.flag(key,flag)
    if support:
        checks.update(shaft=support.results())
    if audit:
        audit.finish(checks,mon)
    mon.finish(row,dict(**checks,active_rms=rms,active_duty=max(active_ratio),active_axes=active_ratio,
                skid_normal_N=np.mean(normals),skid_peak_N=max(normals),peak_drag_N=peak_load,
                ground_by_phase={k:a/b for k,(a,b) in stages.items()},acquired=grip,initial_mm=acquired*1000,loss_ms=lost*1000,
                slip_mm=slip*1000,contact=contact/carried,path_mm=worst*1000,far_x=high,
                reverse_mm=rev*1000,turn_deg=math.degrees(turn),end_mm=final_err*1000,
                heading_error_deg=math.degrees(heading_error),swivel_deg=math.degrees(swivel_peak),
                trigger_fraction=pressed/count if s.trigger else None,trigger_max_mm=peak_button*1000,
                trigger_end_mm=button*1000,park_mm=error*1000,park_deg=math.degrees(heading),
                final_tilt_rad=tilt[0],settling_mps=settling,retreat_mm=min(np.linalg.norm(local,axis=1))*1000,
                max_descent_mps=max_descent,duration_s=s.duration,speed_ratio=speed))
