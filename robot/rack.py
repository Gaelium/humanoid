"""Rack and pinion metrology in SI. One motor drives two opposed sliders."""
import math

RADIUS=.010
EFFICIENCY=.82
RATED=10.*.0980665
STALL=30.*.0980665
NO_LOAD=math.pi/3./.222
FREE=NO_LOAD*RADIUS
TARGET=.040
TRAVEL=.054
FSTALL=STALL*EFFICIENCY/(2*RADIUS)
DAMPING=FSTALL/FREE
CAP=.79*FSTALL


def actuator(name,limit=36.,shared=False):
    """Input in equivalent zero-speed N per side. Positive opens the hand."""
    axis='tendon="mean"' if shared else f'joint="{name}"'
    return (f'<general name="{name}" {axis} gainprm="1" biastype="affine" '
            f'biasprm="0 0 {-DAMPING}" ctrllimited="true" ctrlrange="{-FSTALL} {FSTALL}" '
            f'forcelimited="true" forcerange="{-limit} {limit}"/>')


def voltage(request,speed):
    return min(CAP,max(-CAP,request+DAMPING*speed))


def schedule(c,close,take,release,leave,start=0.):
    """The actual reference, after any partial replan. Preserve stationary dwells."""
    if take-close<.45+c["jaw_wait"]-1.e-7 or leave-release<.36+c["jaw_wait"]-1.e-7:
        raise ValueError("Missing jaw dwell in the live plan")
    return dict(close_s=start+close,move_s=start+take,open_s=start+release,withdraw_s=start+leave)


def demands(u,velocity):
    """Signed effort at the motor and idealized fraction of a DC motor curve."""
    torque=u*RADIUS/EFFICIENCY
    watts=torque*velocity/RADIUS
    curve=abs(velocity)/FREE+abs(torque)/STALL if watts>0. else 0.
    return torque,watts,curve


class MotorClock:
    """Voltage hold independent of integration clock. No actuator writes to hardware."""
    ENCODER=math.tau*RADIUS/4096.
    SPEED={k:v*math.tau*RADIUS/60. for k,v in (("fine",.0146),("coarse",.732))}

    def __init__(self,spec,dt,out):
        self.period=spec["period"]
        self.dt=dt
        self.every=round(self.period/dt)
        self.key=spec["feedback"]
        if self.every<1 or abs(self.every*dt-self.period)>1.e-10:
            raise ValueError("Motor sample must span an integer number of integration steps")
        if self.key not in (*self.SPEED,"exact","difference"):
            raise ValueError("Unknown speed sensor")
        self.tick=0
        self.value=0.
        self.pos=None
        self.out=out
        out.update(samples=0,peak_pwm=0.,max_error_mm_s=0.,limited_ms=0.)
        self.limited=False

    def update(self,request,speed,position,ceiling):
        if self.tick%self.every==0:
            v=speed
            if self.key in self.SPEED:
                q=self.SPEED[self.key]
                v=round(v/q)*q
            elif self.key=="difference":
                pos=round(position/self.ENCODER)
                v=0. if self.pos is None else (pos-self.pos)*self.ENCODER/self.period
                self.pos=pos
            value=voltage(request,v)
            self.limited=abs(value)>=ceiling
            self.value=max(-ceiling,min(ceiling,value))
            if self.key!="exact":
                self.value=round(1000.*self.value/FSTALL)*.001*FSTALL
            self.out["samples"]+=1
            self.out["peak_pwm"]=max(self.out["peak_pwm"],abs(self.value)/FSTALL)
            error=abs(speed-v)*1000
            self.out["max_error_mm_s"]=max(self.out["max_error_mm_s"],error)
        if self.limited:
            self.out["limited_ms"]+=1000*self.dt
        self.tick+=1
        return self.value


class Reading:
    def __init__(self,v,tag,out):
        left,right=[v.joint(tag+k) for k in "lr"]
        self.left,self.right=left.qpos,right.qpos
        self.a,self.b=left.qvel,right.qvel
        self.f,self.g=[v.actuator(tag+k).force for k in "lr"]
        self.u,self.w=[v.actuator(tag+k).ctrl for k in "lr"]
        self.saved=None
        self.ceiling=CAP
        self.clock=None
        self.previous=.5*float(self.a[0]+self.b[0])
        self.out=out
        self.sq=0.
        self.n=0
        out.update(speed_mm_s=0.,speed_at_s=None,opening_mm_s=0.,closing_mm_s=0.,
                   peak_Nm=0.,rms_Nm=0.,peak_W=0.,work_J=0.,curve=0.,outside_ms=0.,
                   excess_ms=0.,free_ms=0.,driven_ms=0.,coast_ms=0.,path_mm=0.,
                   min_mm=1.e4,max_mm=0.,asymmetry_mm=0.,first_curve_s=None,
                   peak_effort_s=None,peak_rate_force_N=0.)

    def before(self):
        # Keep the outer controller's held force signal, also on lost packets.
        left,right=self.saved=(float(self.u[0]),float(self.w[0]))
        request=.5*(left+right)
        speed=.5*float(self.a[0]+self.b[0])
        if self.clock is None:
            value=min(self.ceiling,max(-self.ceiling,voltage(request,speed)))
        else:
            position=.5*float(self.left[0]+self.right[0])
            value=self.clock.update(request,speed,position,self.ceiling)
        self.u[0]=self.w[0]=value

    def sample(self,t,dt):
        if self.saved is not None:
            self.u[0],self.w[0]=self.saved
            self.saved=None
        q=.5*float(self.left[0]+self.right[0])
        v=.5*float(self.a[0]+self.b[0])
        effort=float(self.f[0]+self.g[0])
        # Applied efforts refer to the beginning of the completed step.
        tau,power,load=demands(effort,self.previous)
        self.previous=v
        out=self.out
        self.sq+=tau*tau
        self.n+=1
        out["rms_Nm"]=math.sqrt(self.sq/self.n)
        if abs(tau)>out["peak_Nm"]:
            out.update(peak_Nm=abs(tau),peak_effort_s=t)
        out["work_J"]+=dt*max(0.,power)
        out["peak_W"]=max(out["peak_W"],power)
        out["curve"]=max(load,out["curve"])
        if load>1.:
            out["outside_ms"]+=dt*1000
            if out["first_curve_s"] is None:
                out["first_curve_s"]=t
        out["path_mm"]+=abs(v)*dt*1000
        out["min_mm"]=min(out["min_mm"],q*1000)
        out["max_mm"]=max(out["max_mm"],q*1000)
        out["asymmetry_mm"]=max(out["asymmetry_mm"],1000*abs(float(self.left[0]-self.right[0])))
        out["opening_mm_s"]=max(out["opening_mm_s"],v*1000)
        out["closing_mm_s"]=max(out["closing_mm_s"],-v*1000)
        if abs(v)*1000>out["speed_mm_s"]:
            out.update(speed_mm_s=1000*abs(v),speed_at_s=t+dt,peak_rate_force_N=effort)
        if abs(v)>TARGET:
            out["excess_ms"]+=dt*1000
            out["driven_ms" if v*effort>0. else "coast_ms"]+=dt*1000
        if abs(v)>FREE:
            out["free_ms"]+=dt*1000


class Audit:
    def __init__(self,b,v,checks):
        self.dt=b.dt
        self.active=b.jaw_drive=="voltage"
        checks["jaw_drive"]=self.data={k:{} for _,k in b.arms}
        self.readers=[Reading(v,k,g) for k,g in self.data.items()]
        if b.jaw_clock:
            for r in self.readers:
                r.clock=MotorClock(b.jaw_clock,self.dt,r.out)

    def before(self):
        if self.active:
            for r in self.readers:
                r.before()

    def probe(self,tag,cap):
        if not self.active or not 0.<cap<=.79:
            raise ValueError("Invalid probe voltage")
        self.readers[list(self.data).index(tag)].ceiling=cap*FSTALL

    def observe(self,t):
        for r in self.readers:
            r.sample(t,self.dt)

    def flags(self):
        for name,key,bound in (("jaw_speed","speed_mm_s",TARGET*1000),("jaw_free","free_ms",0.),
                               ("jaw_duty","rms_Nm",RATED),("jaw_power","curve",1.),
                               ("jaw_stroke","max_mm",TRAVEL*1000)):
            if max(x[key] for x in self.data.values())>bound:
                yield name
