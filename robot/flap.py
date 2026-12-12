"""A hand-driven board panel for the cross fold. No active board or fabric attachments."""
import math

import mujoco as mj
import numpy as np

from . import cloth
from .ledger import digest
from .machine import Build,DESIGNS,Servo,vec,DARK,ORANGE
from .monitor import Monitor
from .path import Path

H=cloth.HEIGHT
FRONT=.41
HINGE_X=.645
HANDLE_X=.367
HANDLE_Y=.280
STOW=[.189,-.200,.655,0.,-1.32,0.]


def fixture(c,y):
    axis=c.get("axis",.019)
    hx=c.get("pin_x",HANDLE_X)
    # Static slotted guide in front of the moving panel.
    static=cloth.table(dict(c,end=.41,board=.207),y)
    if c.get("fence"):
        fence=c["fence"]
        static+=f'<geom name="fence" type="box" size=".23 .006 {fence/2}" pos=".645 -.20 {H+fence/2}" rgba="{DARK}"/>'
    panel_mu=c.get("panel_mu",.55)
    priority='priority="1"' if "panel_mu" in c else ""
    static+=f"""
      <geom name="lower" type="box" pos=".645 -.132 {H-.006}" size=".235 .1315 .006"
            rgba=".66 .55 .43 1" friction="{c.get('liner',.55)} .003 .0001"/>
      <body name="wing" pos=".645 0 {H+axis}">
        <joint name="fold" type="hinge" axis="1 0 0" range="0 3.075"
               solreflimit=".006 1" damping=".036" frictionloss=".026"/>
        <geom type="box" name="panel" mass="{c.get('panel_mass',.32)}" size=".235 .1315 .006"
              pos="0 .132 {-axis-.006}" {priority} friction="{panel_mu} .003 .0001" rgba=".53 .67 .63 1"/>
        <geom type="box" name="bracket" mass=".035" size=".017 .021 .012"
              pos="-.222 .269 {-axis-.006}" rgba="{DARK}"/>
        <body name="pin" pos="{hx-HINGE_X} {HANDLE_Y} {-axis-.006}">
          <joint type="hinge" axis="1 0 0" damping=".002" frictionloss=".006"/>
          <geom type="capsule" name="pin" mass=".054" fromto="-.035 0 0 {.413-hx} 0 0"
              size=".014" friction=".9 .003 .0001" rgba="{ORANGE}"/>
        </body>
      </body>"""
    return static


def handle(c,theta):
    z=-c.get("axis",.019)-.006
    a,b=math.cos(theta),math.sin(theta)
    return [c.get("pin_x",HANDLE_X),HANDLE_Y*a-z*b,H+c.get("axis",.019)+HANDLE_Y*b+z*a,0,0,0]


class Motion:
    def __init__(self,c):
        self.c=c
        self.first,self.y,self.close,self.lift,self.release=cloth.motion(c)
        q=self.first.duration
        last=cloth.poses(self.first.at(q)[0],self.y)
        pin=handle(c,0.)
        above=[.263,HANDLE_Y,1.030,0,0,0]
        approach=[.263,*pin[1:]]
        reach=q+5.+c.get("tuck_time",5.1)
        self.arrive=reach+1.7
        self.change=Path([[q,*last[0],*last[1]],
                          [q+5.0,*above,.263,-.25,1.03,0,0,0],
                          [reach,*approach,*STOW],
                          [self.arrive,*pin,*STOW]])
        self.start=self.arrive+.65
        self.top=self.start+c.get("swing_time",12.5)
        self.home=self.top+.55+c.get("swing_time",12.5)
        a=c["extent"]
        self.turn=Path([[self.start,0],[self.top,a],[self.top+.55,a],[self.home,0]])
        self.open=self.home+.28
        self.duration=self.open+2.8
        self.press=c.get("press",False)
        self.clear_time=0.
        if self.press:
            hold=[.68,c["press_y"],H+.072-c["sink"],math.pi/2,0.,0.]
            high=[*hold[:2],1.05,*hold[3:]]
            right=[.644,-.381,1.095,math.pi/2,0.,0.]
            self.change=Path([[q,*last[0],*last[1]],[q+5.,*above,*high],
                              [reach,*approach,*hold],[self.arrive,*pin,*hold]])
            middle=self.start+8.
            self.clear_time=middle+5.4
            self.top=self.clear_time+6.6
            self.home=self.top+.55+c.get("swing_time",12.5)
            self.turn=Path([[self.start,0],[middle,1.50],[self.clear_time,1.50],
                            [self.top,a],[self.top+.55,a],[self.home,0.]])
            self.right=Path([[self.arrive,*hold],[middle,*hold],[middle+2.,*high],
                             [self.clear_time,*right]])
            self.open=self.home+.28
            self.duration=self.open+2.8
        withdraw=[c.get("retreat_x",approach[0]),*approach[1:]]
        self.withdraw=Path([[self.open+.48,*pin],[self.open+2.22,*withdraw],[self.duration,*withdraw]])

    def command(self,t):
        if t<self.first.duration:
            return cloth.poses(self.first.at(t)[0],self.y)
        if t<self.arrive:
            return self.change.at(t)[0].reshape(2,6)
        right=self.right.at(t)[0] if self.press else STOW
        if t<self.open:
            return [handle(self.c,self.turn.at(t)[0][0]),right]
        return [self.withdraw.at(t)[0],right]

    def jaws(self,t,gap):
        if t<self.first.duration:
            if self.close<=t<self.release:
                return -min(1.,.15+(t-self.close)/.15)*self.c["squeeze"]
            return np.clip(1200*(.021-gap),-9.,9.)
        drive=np.clip(1100*(.031-gap),-12.,12.)
        if self.press:
            drive[2:]=np.clip(1100*(.048-gap[2:]),-12.,12.)
        if self.arrive+.1<=t<self.open:
            drive[:2]=-min(1.,.2+(t-self.arrive-.10)/.21)*self.c.get("pin_force",16.)
        return drive


def build(c):
    program=Motion(c)
    b=Build(DESIGNS[c["design"]],c["dt"],c["contact"])
    b.base(list(zip((1,-1),program.command(0))),.042)
    for tag in "ab":
        b.equalities.append(f'<joint joint1="{tag}l" joint2="{tag}r" polycoef="0 1 0 0 0" solref=".003 1" solimp=".94 .99 .001"/>')
    b.bodies.extend((fixture(c,program.y),cloth.fabric(c)))
    xml=b.xml().replace('iterations="35"',f'solver="Newton" iterations="{c["iterations"]}"')
    if c.get("dense"):
        xml=xml.replace("<option ",'<option jacobian="dense" ')
    m,v,xml=b.create(xml)
    return b,m,v,xml,program


def folded(points,after,nx,ny):
    grid=points.reshape(nx,ny,3)
    j=ny//2
    left=grid[:,j+1:]
    right=grid[:,:j][:,::-1]
    prior=after.reshape(nx,ny,3)[:,:j][:,::-1]
    error=np.linalg.norm(left[:,:,:2]-right[:,:,:2],axis=2)*1000
    shift=np.linalg.norm(right[:,:,:2]-prior[:,:,:2],axis=2)*1000
    m=cloth.folded(points,after,nx,ny)
    return dict(cross_mm=np.median(error),cross90_mm=np.percentile(error,90),
                shift_mm=np.median(shift),across=np.mean(left[:,:,1]<0),
                retained_mm=m["fold_mm"],retained90_mm=m["p90_mm"])


def solve(c,row,capture=None):
    parallel=c.get("layout")=="thirds"
    if parallel:
        from . import thirds
    b,m,v,xml,s=thirds.build(c) if parallel else build(c)
    row["assets_sha256"]=digest(xml.encode())
    servo=Servo(b,m,v)
    mon=Monitor(b,m,v,servo)
    n=round(.005/b.dt)
    nx,ny=c["mesh"]
    pts=v.flexvert_xpos
    initial=pts.copy()
    previous=initial.copy()
    pads=[{m.geom(tag+k+"pad").id for k in "lr"} for tag in "ab"]
    idx=[np.argmin(np.linalg.norm(initial[:,:2]-[cloth.X,sign*s.y],axis=1)) for sign in (1,-1)]
    pin=m.geom("pin").id
    first_allowed={(p,-1) for p in mon.pad}
    second_allowed={(p,pin) for p in pads[0]}
    if s.press:
        second_allowed.update((p,-1) for p in pads[1])
    tcp=v.site("atcp").xpos
    knob=v.body("pin").xpos
    wing=v.joint("fold").qpos
    acquired=np.zeros(2,dtype=bool)
    lifted=np.zeros(2)
    gripped=False
    history=[]
    profiles=[]
    pressure=0.
    pressing=set()
    wrench=np.zeros(6)
    max_drift=peak_angle=peak_strain=frame=0
    body=c.get("board",.265)
    first=None
    for i in range(round(s.duration/b.dt)):
        t=i*b.dt
        if t+1e-7>=servo.next:
            servo.drive(s.command(t),close=s.jaws(t,v.qpos[servo.gap_q]))
        mj.mj_step(m,v)
        if i%n:
            continue
        if v.time<t or not np.all(np.isfinite(v.qpos)):
            row.update(outcome="fail",cause="simulation",events=["solver"],metrics=dict(instability_s=t))
            return
        pairs=mon.sample(t,n*b.dt,first_allowed if t<s.first.duration else second_allowed)
        speed=np.linalg.norm(pts-previous,axis=1)/(n*b.dt)
        previous[:]=pts
        peak_strain=max(peak_strain,np.amax(abs(v.flexedge_length/m.flexedge_length0-1)))
        held={p for p,g in pairs if p in mon.pad and g==-1}
        handle_contact={p for p,g in pairs if p in mon.pad and g==pin}
        touched=np.array([len(held&a)==2 for a in pads])
        angle=wing[0]
        peak_angle=max(peak_angle,angle)
        if s.close<t<=s.lift:
            acquired|=touched
        if s.lift<t<s.release:
            mon.flag("grip",not touched.all(),.1)
            lifted=np.maximum(lifted,pts[idx,2]-H)
        if first is None and t+n*b.dt>=s.first.duration-1e-7:
            after=pts.copy()
            first=(thirds.primary if parallel else cloth.folded)(after,initial,nx,ny)
            board=np.mean((abs(pts[:,2]-H)<=.06)&(pts[:,0]>=.307)&(pts[:,0]<=.88)&(abs(pts[:,1])<=body))
            for k,f in [("acquire",not acquired.all()),("lift",min(lifted)<.13),
                        ("first_release",bool(held) or min(v.site(tag+"tcp").xpos[2]-H for tag in "ab")<.08),
                        ("first_align",first["fold_mm"]>45 or first["p90_mm"]>80),
                        ("first_anchor",first["stationary_mm"]>45),("first_across",first["across"]<.85),
                        ("first_board",board<.95 or np.min(pts[:,2])<H-.04),
                        ("first_settle",np.percentile(speed,95)>.05)]:
                mon.flag(k,f)
            first.update(board=board,strain=peak_strain)
            if c.get("first_only"):
                mon.flag("strain",peak_strain>.25)
                mon.finish(row,dict(first=first,profiles=profiles,end_mm=np.rint(pts*1000).astype(int),duration_s=t))
                return
        drift=np.linalg.norm(tcp-knob)
        if s.press and s.first.duration<t<s.clear_time:
            total=0.
            for j,(a,g) in enumerate(pairs):
                if a in pads[1] and g==-1:
                    mj.mj_contactForce(m,v,j,wrench)
                    total+=wrench[0]
                    if s.start<=t<s.start+8:
                        pressing.add(a)
            pressure=max(pressure,total)
        if s.arrive+.4<=t<=s.start:
            gripped |= len(handle_contact)==2
        if s.start<t<s.open:
            max_drift=max(max_drift,drift)
            mon.flag("handle_drift",drift>.015)
            mon.flag("pinch",len(handle_contact)!=2,.10)
        if s.top<=t<s.top+.55:
            mon.flag("angle",abs(angle-c["extent"])>.05)
        if i%round(1./b.dt)==0:
            if parallel and t<=s.first.duration:
                section=pts.reshape(nx,ny,3)[:,ny//2,:][:,[0,2]]-[0,H]
                profiles.append([round(t),np.rint(section*1000).astype(int).tolist()])
            if s.start<=t<=s.home and round(t)%2==0:
                grid=pts.reshape(nx,ny,3)
                if parallel:
                    profile=grid[:,[1,ny-2],:][:,:,[0,2]].transpose(1,0,2)-[0,H]
                else:
                    profile=grid[[1,nx-2],:,1:]-[0,H]
                profiles.append([round(t),np.rint(profile*1000).astype(int).tolist()])
            history.append([round(t,1),round(angle,3),round(drift*1000,2),len(handle_contact),
                            round(np.min(pts[:,1])*1000),round(np.max(pts[:,1])*1000)])
        if capture and t+1e-7>=frame/capture.fps:
            from .film import camera
            firstpart=t<s.first.duration
            focus=v.site("btcp").xpos if firstpart else knob
            phase="First fold" if firstpart else "Reposition" if t<s.start else "Cross fold" if t<s.top else "Reset panel" if t<s.open else "Retreat"
            if parallel:
                phase=phase.replace("Cross fold","Fold in thirds")
            capture.frame(m,v,t,dict(angle=math.degrees(angle),drift=drift*1000,
                          grips=int(touched.sum()),strain=peak_strain*100,handle=len(handle_contact)),
                          [camera((.49,0,.79),1.87,139,-49),camera(focus,.51,119,-17)],
                          [("Cloth pinches","grips","",None),("Panel angle","angle","deg",None),
                           ("Handle pads","handle","",None),("Peak strain","strain","%",25)],phase)
            frame+=1
    result=(thirds.final if parallel else folded)(pts,after,nx,ny)
    valid=(pts[:,0]>=.307)&(pts[:,0]<=.88)&(abs(pts[:,1])<=body)&(abs(pts[:,2]-H)<=.080)
    for key,f in [("panel_grasp",not gripped),("panel_reset",abs(angle)>.05),
                  ("retreat",len(held)+len(handle_contact)>0 or drift<.08),
                  ("cross_align",result["cross_mm"]>45 or result["cross90_mm"]>80),
                  ("retain",result["retained_mm"]>45 or result["retained90_mm"]>80),
                  ("shift",result["shift_mm"]>45),("across",result["across"]<.85),
                  ("strain",peak_strain>.25),("board",np.mean(valid)<.95 or min(pts[:,2])<H-.04),
                  ("settle",np.percentile(speed,95)>.05)]:
        mon.flag(key,f)
    if parallel:
        result.update(height95_mm=np.percentile(pts[:,2]-H,95)*1000,
                      span_mm=np.ptp(pts[:,:2],axis=0)*1000)
        mon.flag("flat",np.percentile(pts[:,2]-H,95)>.055)
        mon.flag("footprint",np.ptp(pts[:,0])>.22 or np.ptp(pts[:,1])>.42)
    if s.press:
        mon.flag("press",len(pressing)<2 or pressure>25.)
    mon.finish(row,dict(**result,pressure_N=pressure,press_contacts=len(pressing),profiles=profiles,first=first,strain=peak_strain,handle=gripped,panel_rad=peak_angle,
               return_rad=angle,drift_mm=max_drift*1000,retreat_mm=drift*1000,
               board=np.mean(valid),end_mm=np.rint(pts*1000).astype(int),history=history,
               duration_s=s.duration))
