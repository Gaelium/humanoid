"""One output shaft feeding two equalized slides through an elastic coupling.

SI units throughout. Slide position increases on opening. The tendon coordinate
is mean slide position minus the equivalent motor displacement. A positive
stretch pulls both slides closed. Only the shaft motor transmits effort.
"""
from dataclasses import dataclass
import math

from .pendulum import M1,M6
from .rack import RADIUS as R, EFFICIENCY, STALL, NO_LOAD, TARGET, TRAVEL, RATED

ENC=math.tau/4096
CTRL=.79*STALL
LIMIT=1.2
MOTORS={"m1":M1,"m6":M6}


@dataclass(frozen=True)
class Coupling:
    k:float
    high:float
    dead:float=.0011
    play:float=.000045
    drag:float=18.

    def travel(self,force):
        """Inverse of the static force per jaw."""
        if not force:
            return 0.
        threshold=self.k*self.dead
        q=min(threshold,abs(force))/self.k+max(0.,abs(force)-threshold)/self.high
        return math.copysign(q+self.play,force)

    def effort(self,stretch,rate):
        q=abs(stretch)-self.play
        elastic=self.k*max(0.,q)+(self.high-self.k)*max(0.,q-self.dead)
        return -math.copysign(elastic,stretch)-self.drag*rate


SPRINGS=dict(stiff=Coupling(40000.,40000.),linear=Coupling(15000.,15000.),
             staged=Coupling(1500.,30000.),damped=Coupling(1500.,30000.,drag=64.),
             long=Coupling(1500.,30000.,dead=.0017),middle=Coupling(2400.,30000.,dead=.0015),
             firm=Coupling(3000.,30000.),early=Coupling(2400.,30000.,dead=.00115))


@dataclass(frozen=True)
class Spec:
    plant:str
    spring:str
    kp:float=35.
    speed:float=.029
    touch:float=.0045
    force:float=31.5
    opening:float|None=None
    face:float=0.
    scale_um:int=100
    cartridge:str|None=None
    pin_inverse:bool=False

    def __post_init__(self):
        if self.cartridge is not None or self.pin_inverse:
            from .pin_law import FITS,SORTED
            if (self.cartridge not in FITS and self.cartridge not in SORTED) or self.spring!="early":
                raise ValueError("Pin transfer requires a registered Early cartridge")
        if self.scale_um not in (25,100):
            raise ValueError("Unregistered slide encoder")
        if self.plant not in MOTORS or self.spring not in SPRINGS or not (
                0.<self.kp<=100. and 0.<self.touch<=self.speed<=TARGET and 0.<self.force<=36.):
            raise ValueError("Invalid series actuator")
        if self.opening is not None and not self.touch<=self.opening<=TARGET:
            raise ValueError("Invalid opening slew")
        if self.face and not 30000.<=self.face<=120000.:
            raise ValueError("Unknown face stiffness")

    def mounted(self,name,sign,shape):
        if not self.face:
            return shape
        drag=1.4*math.sqrt(.065*self.face)
        return (f'<body name="{name}shoe"><joint name="{name}face" type="slide" axis="0 {sign} 0" '
                f'stiffness="{self.face}" damping="{drag}" range="-.0001 .00125" '
                f'solreflimit=".002 1"/>{shape}</body>')


def hub(b,tag,gap):
    s=b.jaw_series
    model=MOTORS[s.plant]
    law=SPRINGS[s.spring]
    name=tag+"input"
    b.start[name]=gap/(2*R)
    b.act.append(f'<general name="{name}" joint="{name}" gainprm="1" biastype="affine" '
                 f'biasprm="0 0 {-STALL/NO_LOAD}" ctrllimited="true" ctrlrange="{-CTRL} {CTRL}" '
                 f'forcelimited="true" forcerange="{-LIMIT} {LIMIT}"/>')
    tracks=(("primary",law.k,law.play,law.drag),
            ("secondary",law.high-law.k,law.dead+law.play,0.))
    if s.cartridge:
        from .pin_law import Pin,DAMPING
        a,secondary=Pin(s.cartridge).parts
        tracks=(("primary",a.linear*.5,a.takeup,DAMPING),
                ("secondary",secondary.linear*.5,secondary.takeup,0.))
    for key,k,q,drag in tracks:
        if not k:
            continue
        b.tendons.append(f'<fixed name="{tag}{key}" stiffness="{2*k}" damping="{2*drag}" '
                         f'springlength="{-q} {q}"><joint joint="{tag}l" coef=".5"/>'
                         f'<joint joint="{tag}r" coef=".5"/><joint joint="{name}" coef="{-R}"/></fixed>')
    # Reallocate 5 g from the carrier. Reflected inertia is relative to the motor housing.
    return (f'<body name="{tag}rotor" pos=".097 0 0">'
            f'<inertial mass=".005" pos="0 0 0" diaginertia="2.5e-7 2e-7 2e-7"/>'
            f'<joint name="{name}" axis="1 0 0" range="-.35 5.4" armature="{model.inertia}" '
            f'damping="{model.viscous}" frictionloss="{model.friction}" solreffriction=".002 1"/>'
            '</body>')


class Regulator:
    """Delayed position commands over a sampled output-position servo."""
    def __init__(self,s,theta):
        self.s=s
        self.law=SPRINGS[s.spring]
        if s.pin_inverse:
            from .pin_law import CENTER
            self.law=CENTER
        self.demand=theta*R
        self.goal=round(theta/ENC)
        self.command=0.

    def request(self,force,left,right):
        s=self.s
        scale=1.e6/s.scale_um
        q=(round(scale*left)+round(scale*right))*(.5/scale)
        u=max(-s.force,min(s.force,force))
        target=q+self.law.travel(u)+2*u*R**2/(EFFICIENCY*s.kp)
        rate=s.opening if s.opening and u>0. else s.speed
        delta=.005*(s.touch if abs(u)<1.2 else rate)
        self.goal=round(self.demand/(R*ENC))
        self.demand+=min(delta,max(-delta,target-self.demand))

    def duty(self,theta):
        error=self.goal-round(theta/ENC)
        return min(CTRL,max(-CTRL,.001*STALL*round(self.s.kp*error*ENC*1000/STALL)))

    def voltage(self,theta):
        self.command=self.duty(theta)
        return self.command


class Reading:
    def __init__(self,b,v,tag,out,bus_tag=None):
        self.dt=b.dt
        self.every=round(.001/b.dt)
        if self.every<1 or abs(self.every*b.dt-.001)>1.e-10:
            raise ValueError("Integration clock must divide 1 ms")
        m=v.model
        name=tag+"input"
        self.plant=MOTORS[b.jaw_series.plant]
        self.act=v.actuator(name)
        self.dof=m.joint(name).dofadr[0]
        self.loss=m.dof_frictionloss
        self.m=m
        self.theta,self.omega=v.joint(name).qpos,v.joint(name).qvel
        self.q,self.p=[v.joint(tag+k).qpos for k in "lr"]
        self.u,self.w=[v.joint(tag+k).qvel for k in "lr"]
        self.shoes=[v.joint(tag+k+"face") for k in "lr"] if b.jaw_series.face else []
        if self.shoes:
            out.update(face_mm_s=0.,face_at_s=None,extension_mm=0.,compression_mm=0.,face_stop_ms=0.)
        self.a,self.c=[v.actuator(tag+k).ctrl for k in "lr"]
        if any(m.actuator(tag+k).gear[0] for k in "lr"):
            raise ValueError("Command signal cannot drive slides directly")
        self.loop=Regulator(b.jaw_series,self.theta[0])
        self.cartridge=None
        if b.jaw_series.cartridge:
            from .pin_law import Pin
            self.cartridge=Pin(b.jaw_series.cartridge)
            self.parts=(m.tendon_stiffness,m.tendon(tag+"primary").id,m.tendon(tag+"secondary").id)
        self.poll=None
        wire=getattr(getattr(b,"wrist_clock",None),"wire",None)
        if wire:
            from .bus_time import JawPoll
            self.poll=JawPoll(wire,self.dt,bus_tag or tag,out)
        self.previous=.5*(self.u[0]+self.w[0])
        self.gain=m.actuator(name).gainprm[0]
        self.tick=0
        self.sq=0.
        self.out=out
        out.update(speed_mm_s=0.,speed_at_s=None,slider_mm_s=0.,slider_at_s=None,
                   peak_Nm=0.,peak_W=0.,rms_Nm=0.,work_J=0.,curve=0.,limited_ms=0.,
                   min_mm=1.e4,max_mm=0.,asymmetry_mm=0.,deflection_mm=0.,peak_N=0.,
                   force_at_s=None,over_ms=0.,probe_N=0.,mean_probe_N=0.,samples=0,
                   probe_samples=0,opening_mm_s=0.,closing_mm_s=0.,first_curve_s=None)

    def before(self):
        loop=self.loop
        if self.tick%(5*self.every)==0:
            loop.request(.5*(self.a[0]+self.c[0]),self.q[0],self.p[0])
        if self.poll:
            self.out["samples"]+=int(self.poll.update(self.tick,loop,self.theta[0]))
        elif self.tick%self.every==0:
            loop.voltage(self.theta[0])
            self.out["samples"]+=1
        # A delayed arm packet may carry a previous voltage. Overwrite at every step.
        self.act.ctrl[0]=loop.command
        self.v=self.omega[0]
        stretch=.5*(self.q[0]+self.p[0])-R*self.theta[0]
        if self.cartridge is not None:
            self.force=self.cartridge.apply(stretch,self.previous-R*self.v,*self.parts)
        else:
            self.force=loop.law.effort(stretch,self.previous-R*self.v)
        load=-2*R*self.force
        effort=self.gain*(loop.command-self.v*STALL/NO_LOAD)
        effort=min(LIMIT*self.gain,max(-LIMIT*self.gain,effort))
        self.loss[self.dof]=self.plant.dry(effort,load,self.v)+abs(load)*(1./EFFICIENCY-1.)

    def sample(self,t,dt):
        self.tick+=1
        self.previous=.5*(self.u[0]+self.w[0])
        out=self.out
        torque=self.act.force[0]
        speed=R*self.omega[0]
        slider=max(abs(self.u[0]),abs(self.w[0]))
        for shoe,axis in zip(self.shoes,(self.u,self.w)):
            rate=1000*abs(axis[0]+shoe.qvel[0])
            if rate>out["face_mm_s"]:
                out.update(face_mm_s=rate,face_at_s=t+dt)
            z=1000*shoe.qpos[0]
            out["extension_mm"]=max(out["extension_mm"],-z)
            out["compression_mm"]=max(out["compression_mm"],z)
            if z<-.10 or z>1.25:
                out["face_stop_ms"]+=1000.*dt
        mean=.5*(self.q[0]+self.p[0])
        power=self.v*torque
        if power>0.:
            curve=abs(torque)/STALL+abs(self.v)/NO_LOAD
            out["curve"]=max(out["curve"],curve)
            if curve>1. and out["first_curve_s"] is None:
                out["first_curve_s"]=t
        self.sq+=torque**2
        out["rms_Nm"]=math.sqrt(self.sq/self.tick)
        out["peak_Nm"]=max(out["peak_Nm"],abs(torque))
        out["work_J"]+=dt*max(0.,power)
        out["peak_W"]=max(out["peak_W"],power)
        if abs(torque)>=LIMIT*self.gain-1.e-9 or abs(self.loop.command)>=CTRL:
            out["limited_ms"]+=1000*dt
        if abs(speed)*1000>out["speed_mm_s"]:
            out.update(speed_mm_s=1000*abs(speed),speed_at_s=t+dt)
        if slider*1000>out["slider_mm_s"]:
            out.update(slider_mm_s=1000*slider,slider_at_s=t+dt)
        out["deflection_mm"]=max(out["deflection_mm"],1000*abs(mean-R*self.theta[0]))
        out["max_mm"]=max(out["max_mm"],1000*max(self.q[0],self.p[0],R*self.theta[0]))
        out["min_mm"]=min(out["min_mm"],1000*min(self.q[0],self.p[0]))
        out["asymmetry_mm"]=max(out["asymmetry_mm"],1000*abs(self.q[0]-self.p[0]))
        out["opening_mm_s"]=max(out["opening_mm_s"],speed*1000)
        out["closing_mm_s"]=max(out["closing_mm_s"],-speed*1000)
        if abs(self.force)>out["peak_N"]:
            out.update(peak_N=abs(self.force),force_at_s=t)
        if abs(self.force)>36.:
            out["over_ms"]+=dt*1000
        if abs(.5*(self.a[0]+self.c[0])+1.07)<1.e-8:
            out["probe_N"]=max(out["probe_N"],abs(self.force))
            out["probe_samples"]+=1
            out["mean_probe_N"]+=(-self.force-out["mean_probe_N"])/out["probe_samples"]


class Audit:
    def __init__(self,b,v,checks):
        self.dt=b.dt
        checks["jaw_drive"]=self.data={k:{} for _,k in b.arms}
        self.readers=[Reading(b,v,k,g) for k,g in self.data.items()]
        self.tags=dict(zip(self.data,self.readers,strict=True))

    def before(self):
        for r in self.readers:
            r.before()

    def observe(self,t):
        for r in self.readers:
            r.sample(t,self.dt)

    def flags(self):
        if any(not r.tick for r in self.readers):
            yield "jaw_unknown"
        if any(x.get("face_mm_s",0.)>TARGET*1000 for x in self.data.values()):
            yield "face_speed"
        if any(x.get("face_stop_ms") for x in self.data.values()):
            yield "face_stop"
        if any(r.cartridge is not None for r in self.readers) and max(
                x["deflection_mm"] for x in self.data.values())>2.65:
            yield "hard_stop"
        for name,key,bound in (("jaw_speed","speed_mm_s",TARGET*1000),
                               ("slider_speed","slider_mm_s",TARGET*1000),
                               ("jaw_duty","rms_Nm",RATED),("jaw_power","curve",1.),
                               ("jaw_stroke","max_mm",TRAVEL*1000),("spring_stop","deflection_mm",3.),
                               ("spring_force","peak_N",36.)):
            if max(x[key] for x in self.data.values())>bound:
                yield name


class Release:
    """Bounded diagnostic only. No change to commands or simulation state."""
    def __init__(self,v,audit,checks,switch=None):
        self.reader=audit.tags["b"]
        self.sled=v.joint("bcenter")
        self.left,self.right=[v.joint(k) for k in ("bl","br")]
        self.switch=switch
        self.dt=audit.dt
        self.every=round(.0025/self.dt)
        if not math.isclose(self.every*self.dt,.0025):
            raise ValueError("Diagnostic spacing must be an exact step multiple")
        checks["separation"]=self.out=dict(series=[],slider_mm_s=0.,mean_mm_s=0.,
              differential_mm_s=0.,shaft_mm_s=0.,guide_mm_s=0.,command_ms=None,peak=None)

    def observe(self,t,release):
        dt=self.dt
        step=round((t-release)/dt)
        if step*dt<-.010 or step*dt>.240:
            return
        r=self.reader
        out=self.out
        a,b=1000*r.u[0],1000*r.w[0]
        peak=max(abs(a),abs(b))
        shaft=1000*R*r.omega[0]
        guide=1000*self.sled.qvel[0]
        command=.5*(r.a[0]+r.c[0])
        if command>0. and out["command_ms"] is None:
            out["command_ms"]=1000*(t-release)
        out["mean_mm_s"]=max(out["mean_mm_s"],.5*abs(a+b))
        out["differential_mm_s"]=max(out["differential_mm_s"],.5*abs(a-b))
        out["shaft_mm_s"]=max(out["shaft_mm_s"],abs(shaft))
        out["guide_mm_s"]=max(out["guide_mm_s"],abs(guide))
        save=step%self.every==0
        if save or peak>out["slider_mm_s"]:
            # Controls and forces evaluated at t, state is from the end of the step.
            sample=[1000*(t+dt-release),command,1000*R*r.theta[0],shaft,
                    1000*r.q[0],1000*r.p[0],a,b,r.force,
                    self.left.qfrc_constraint[0],self.right.qfrc_constraint[0],
                    1000*self.sled.qpos[0],guide,1000*self.switch[0] if self.switch is not None else None]
            for shoe,axis in zip(r.shoes,(r.u,r.w)):
                sample.extend((1000*shoe.qpos[0],1000*(axis[0]+shoe.qvel[0])))
            if save:
                out["series"].append(sample)
            if peak>out["slider_mm_s"]:
                out.update(peak=sample,slider_mm_s=peak)
