"""Shared geometry and kinematic commands for the ordinary surface acquisition tests."""
from dataclasses import dataclass
import math
import numpy as np
from .textile import rectangle,Sheet


@dataclass(frozen=True)
class Tip:
    body: str
    half: tuple
    angle: float
    mu: float
    kz: float
    drive: bool=False

    @property
    def support(self):
        """Half extent of the oriented box or radius of a roller."""
        x,y,z=self.half
        s,c=abs(math.sin(self.angle)),abs(math.cos(self.angle))
        return np.array([c*x+s*z,y,s*x+c*z])


@dataclass(frozen=True)
class NarrowEnd(Tip):
    cutback: float=.018


@dataclass(frozen=True)
class VariableStrip(NarrowEnd):
    strip_span: float=.044


def tips(c):
    if "strip_span" in c and c["gripper"]!="stepped":
        raise ValueError("A separate span only applies to the stepped fingertip")
    high=c.get("pad_mu",1.10)
    soft=c.get("flex_N_m",950.)
    stiff=c.get("rigid_N_m",6500.)
    sole=c.get("span",.044)*.5
    def make(arch,side):
        if arch in ("broad","flex"):
            return Tip("box",(.008,.052,.029),0.,c.get("face_mu",.85),stiff if arch=="broad" else soft)
        if arch=="stepped":
            if "shoe_span" in c:
                raise ValueError("Use the registered stepped profile")
            shape=("stepped",(.008,.052,.029),0.,c.get("face_mu",.85),c.get("nose_N_m",stiff))
            if "strip_span" in c:
                from .pad_shape import strip_width,step_length,STEP
                return VariableStrip(*shape,cutback=step_length(c.get("cutback",STEP)),
                                     strip_span=strip_width(c["strip_span"]))
            if "cutback" in c:
                from .pad_shape import step_length
                return NarrowEnd(*shape,cutback=step_length(c["cutback"]))
            return Tip(*shape)
        if arch in ("round","fillet"):
            from .pad_shape import half_span
            return Tip(arch,(.008,half_span(c.get("shoe_span",.104)),.029),0.,c.get("face_mu",.85),c.get("nose_N_m",stiff))
        if arch=="pinch":
            return Tip("box",(.005,sole,.012),0.,high,soft)
        if arch=="toe":
            # On both fingers the lowest point faces the nip.
            return Tip("box",(.009,sole,.00125),-side*c.get("slope",.27),c.get("toe_mu",high),soft)
        if arch in ("fixed","roller"):
            r=c.get("roll_r",.009)
            return Tip("roller",(r,sole,r),0.,high,soft,arch=="roller")
        if arch=="capsule":
            r=c.get("roll_r",.009)
            if not .0005<r<sole<=.052:
                raise ValueError("Capsule needs a straight contact strip and a valid radius")
            return Tip("capsule",(r,sole,r),0.,high,soft)
        raise ValueError(arch)
    arch=c["gripper"]
    names={"sweep":("toe","roller"),"rake":("toe","pinch"),"anchor":("broad","roller")}.get(arch,(arch,arch))
    return tuple(make(a,s) for a,s in zip(names,[-1,1]))


def fabric(c):
    if "focus_mm" in c:
        from .microgrid import contact_sheet
        sheet=contact_sheet(c)
    else:
        sheet=rectangle(c["mesh"],c["size"],c.get("diagonal","alternate"))
    n=len(sheet.vertices)
    rest=[]
    tri=[]
    start=[]
    for j in range(c.get("layers",1)):
        # Different pieces are far apart in the rest mesh, not filtered as local neighbors.
        rest.append(sheet.vertices+np.array([0.,0.,1.0*j]))
        tri.append(sheet.triangles+j*n)
        dx,dy=c.get("shift",[0.,0.]) if j else [0.,0.]
        z=c["radius"]+.00035+j*(2*c["radius"]+.00020)
        world=sheet.vertices+np.array([-.5*c["size"][0]+dx,-.5*c["size"][1]+dy,z])
        if c.get("slack"):
            # The angled segments retain full rest lengths in both in-plane directions.
            from scipy.optimize import brentq
            length=c["size"][0]
            nx,ny=c["mesh"]
            h=length/(nx-1)
            phase=np.random.default_rng(c["seed"]+j).uniform(0.,2*np.pi)
            wave=np.cos(np.linspace(phase,phase+10*np.pi,nx))
            def segments(amplitude):
                return np.sqrt(h*h-np.diff(wave*amplitude)**2)
            amp=brentq(lambda a:segments(a).sum()-(1.-c["slack"])*length,0.,.49*h)
            grid=world.reshape(nx,ny,3)
            grid[:,:,0]=(np.r_[0.,np.cumsum(segments(amp))]-.5*length*(1.-c["slack"])+dx)[:,None]
            grid[:,:,2]+=amp*(wave-wave.min())[:,None]
        start.append(world)
    return Sheet(np.vstack(rest),np.vstack(tri)),np.vstack(start),n


def blend(t,a,b):
    u=np.clip((t-a)/(b-a),0.,1.)
    return u**3*(10.+u*(-15.+6*u))


@dataclass(frozen=True)
class Timing:
    """Extra seconds in a pinch. Lift, hold and final settle keep their lengths."""
    gather:float=0.
    pause:float=0.
    opening:float=0.

    @property
    def carry(self):
        return round(self.gather+self.pause,8)

    @property
    def retreat(self):
        return round(self.carry+self.opening,8)

    @classmethod
    def plan(cls,c):
        extra=c.get("pinch_timing")
        if extra is None:
            return cls()
        s=cls(**extra)
        if (c["task"]!="pinch" or c["model"]!="shell_pick" or
                any(not 0.<=v<=3. or abs(round(100*v)-100*v)>1.e-8 for v in extra.values())
                or abs(c.get("duration",5.6)-5.6-s.retreat)>1.e-8):
            raise ValueError("Pinch delays must keep the original scoring windows")
        return s


def trajectory(c,claws,t):
    """Positions of COM spring references, additional closing effort and driven spin."""
    dt=c["dt"]
    origin=c.get("center",[0.,0.])
    supply=c.get("preload",1.8)
    close=c.get("squeeze",2.3)
    approach=blend(t,.10,.52)
    delay=Timing.plan(c)
    held=t-delay.carry
    pinch=blend(t,.68,1.68+delay.gather)
    effort=blend(t-delay.gather,1.55,1.75)
    lift=blend(held,1.87,3.05)
    release=blend(held,3.42,4.42+delay.opening)
    leave=blend(t-delay.retreat,4.48,5.12)
    gap=c.get("opening",.036)*(1.-pinch+release)+c.get("minimum",.0008)*(pinch-release)
    spin=c.get("spin",5.0)*(blend(t,.64,.84)-blend(t-delay.gather,1.52,1.71))
    spin-=c.get("backspin",0.)*(blend(held,3.42,3.52)-blend(held,3.69,3.79))
    nominal=c["radius"]*2*c.get("layers",1)
    columns=[]
    for i,(tip,side) in enumerate(zip(claws,[-1,1])):
        anchor=origin[0]+side*(gap*.5+tip.support[0])
        height=nominal+tip.support[2]+(.020*(1.-approach)-supply/tip.kz*approach)*(1.-lift)+.068*lift+.034*leave
        effort_command=side*close*(effort-blend(held,3.37,3.46))
        omega=side*spin*int(tip.drive)
        columns.append(np.stack([anchor,np.full_like(t,origin[1]),height,effort_command,omega],axis=-1))
    return np.stack(columns,axis=1)


def schedule(c):
    dt=c["dt"]
    n=round(c.get("duration",5.6)/dt)
    # The interpolator evaluates the timed command, never a material coordinate.
    t=np.arange(n+1)*dt
    q=trajectory(c,tips(c),t)
    v=np.diff(q[:,:,:3],axis=0)/dt
    if not np.isfinite(q).all():
        raise ValueError("Invalid request")
    if np.max(abs(v[:,:,0]))>.0401 or np.max(-v[:,:,2])>.1201:
        raise ValueError("Command exceeds the hand or lift speed")
    return q,v


def matrix(pose):
    x,y,z,w=pose[3:]
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def tilt(tip):
    a=tip.angle
    return np.array([[np.cos(a),0.,np.sin(a)],[0.,1.,0.],[-np.sin(a),0.,np.cos(a)]])


def distance(x,pose,tip):
    local=(x-pose[:3])@(matrix(pose)@tilt(tip))
    if tip.body in ("fillet","capsule"):
        r=tip.half[0]
        core=np.array(tip.half)-r
        return np.linalg.norm(local-np.clip(local,-core,core),axis=1)-r
    if tip.body=="roller":
        d=np.column_stack([np.linalg.norm(local[:,[0,2]],axis=1)-tip.half[0],
                           abs(local[:,1])-tip.half[1]])
    else:
        d=abs(local)-tip.half
    if tip.body in ("round","stepped"):
        xh,yh,zh=tip.half
        center=xh-zh
        # Cross section is the union of a vertical shaft and a circular nose.
        radial=np.hypot(local[:,0],local[:,2]-center)-xh
        d[:,0]=np.where(local[:,2]<center,radial,d[:,0])
        d[:,2]=local[:,2]-zh
    def signed(a):
        return np.linalg.norm(np.maximum(a,0.),axis=1)+np.minimum(np.max(a,axis=1),0.)
    if tip.body=="stepped":
        from .pad_shape import STRIP,STEP
        # SDF of the union. In the shared interior the nearest exposed
        # face can be the inside corner at the root of the narrow part.
        step=getattr(tip,"cutback",STEP)
        back=abs(local-[0.,0.,.5*step])-[xh,yh,zh-.5*step]
        d[:,1]=abs(local[:,1])-.5*getattr(tip,"strip_span",STRIP)
        combined=np.minimum(signed(d),signed(back))
        corner=np.column_stack([back[:,0],back[:,1],d[:,2],
                                -np.hypot(d[:,1],local[:,2]+zh-step)])
        both=(d.max(axis=1)<0)&(back.max(axis=1)<0)
        return np.where(both,corner.max(axis=1),combined)
    return signed(d)


class Score:
    """Reduce 100 Hz geometry samples online. Force channels run at the physics rate."""
    def __init__(self,c,sheet,x,n):
        self.initial=x
        self.n=n
        self.tips=tips(c)
        self.c=c
        self.delay=Timing.plan(c)
        self.at_lift=None
        self.weight=sheet.mass_fraction[-n:]*c.get("layers",1)
        self.series=[]
        self.ref=None
        self.patch=None
        self.min_pad=float("inf")
        self.min_z=float("inf")
        self.under=np.zeros(2)
        self.tracking=0.
        self.window=[]
        self.end=0.
        self.approach=None

    def sample(self,t,x,poses):
        c=self.c
        n=self.n
        top=x[-n:]
        origin=self.initial[-n:]
        if abs(t-.4)<1.e-6:
            self.approach=np.ptp(top[:,2])*1000
        dz=top[:,2]-origin[:,2].min()
        raised=np.dot(self.weight,dz>=.025)
        center=poses[:,:3].mean(axis=0)
        gap=(poses[1,0]-poses[0,0])-sum(tip.support[0] for tip in self.tips)
        ds=np.stack([distance(x,p,tip) for p,tip in zip(poses,self.tips)])
        self.min_pad=min(self.min_pad,np.min(ds))
        underside=min(p[2]-np.dot(abs((matrix(p)@tilt(tip))[2]),tip.half)
                       if tip.body!="roller" else
                       p[2]-tip.half[0]*np.linalg.norm(matrix(p)[2,[0,2]])-tip.half[1]*abs(matrix(p)[2,1])
                       for p,tip in zip(poses,self.tips))
        self.min_z=min(self.min_z,underside)
        held=t-self.delay.carry
        if abs(held-1.87)<1.e-7 and c.get("observe_gather"):
            self.at_lift=dict(time_s=t,gap_mm=1000*gap,ridge_mm=1000*dz.max(),
                              underside_mm=1000*underside)
        if held>=2.08-1e-7 and held<=3.35+1.e-7:
            if self.patch is None:
                self.patch=np.where(np.min(ds[:,-n:],axis=0)<c["radius"]+.002)[0]
            if len(self.patch):
                d=top[self.patch]-center
                if self.ref is None:
                    self.ref=d
                self.tracking=max(self.tracking,np.percentile(np.linalg.norm(d-self.ref,axis=1),90))
        if 3.05-1e-7<=held<=3.35+1e-7:
            self.window.append((dz.max(),raised))
        if len(x)>n:
            low=x[:-n]-self.initial[:-n]
            drift=np.linalg.norm(self.weight@low[:,:2])
            self.under=np.maximum(self.under,[low[:,2].max(),drift])
        self.end=np.min(ds)-c["radius"]
        self.series.append([t,1000*dz.max(),1000*gap,1000*underside,raised,1000*self.tracking])

    def result(self,readings,peak,metrics,events):
        if not np.isfinite(readings).all() or not np.isfinite(peak).all() or peak[10]:
            events.append("contact_solver")
            return
        dt=self.c["dt"]
        clock=(1+np.arange(len(readings)))*dt
        held=clock-self.delay.carry
        keep=(held>=3.05-1.e-8)&(held<3.35-1.e-8)
        final=clock>round(5.12+self.delay.retreat,8)
        force=readings[:,-2:]
        both=np.min(force,axis=1)
        if self.c.get("observe_gather"):
            if self.at_lift is None:
                raise ValueError("No pre-lift sample")
            ready=(held>1.82+1.e-8)&(held<=1.87+1.e-8)
            assert ready.sum()==round(.05/dt)
            metrics.update(at_lift=dict(self.at_lift,both_fraction=np.mean(both[ready]>=.05),
                           mean_contact_N=force[ready].mean(axis=0)))
        if not self.window or not final.any():
            raise ValueError("Missing scoring phase")
        view=np.asarray(self.series)
        high,raised=np.min(self.window,axis=0)
        ok=both[keep]>=.05
        if self.c.get("layers")==2:
            lower=readings[keep,:2].max()
            metrics.update(lower_dwell_N=lower)
            if lower>=.05:
                events.append("lower_bite")
        count=0 if self.patch is None else len(self.patch)
        tests=[("contact",np.mean(ok)<.90),("lift",high<.04 or raised<.05),
               ("slide",count==0 or self.tracking>.012),
               ("second",self.under[0]>=.008 or self.under[1]>=.010),
               ("release",self.end<.040 or np.max(readings[final])>.001),
               ("settle",metrics["end_speed95_m_s"]>.05),
               ("finger_penetration",self.min_pad<-.0005 or self.min_z<-.0005)]
        events.extend(k for k,fail in tests if fail)
        metrics.update(wrinkle_mm=self.approach,peak_jaw_N=peak[0],peak_down_N=peak[1],peak_torque_Nm=peak[2],
                       roller_Nm=peak[3],roller_rad_s=peak[4],vertical_mm=peak[5]*1000,
                       axial_mm=peak[6]*1000,descent_m_s=peak[7],jaw_m_s=peak[8],
                       residual_J=peak[9],top_force_max_N=force.max(axis=0),peak_both_N=both.max(),
                       held_fraction=ok.mean(),hold_min_mm=high*1000,mass_fraction=raised,
                       peak_mm=view[:,1].max(),gap_min_mm=view[:,2].min(),
                       fingers_mm=self.min_pad*1000,table_mm=self.min_z*1000,
                       release_mm=self.end*1000,patch_size=count,slide_mm=self.tracking*1000 if count else None,
                       lower_mm=1000*self.under,top_contact_ms=(both>=.05).sum()*1000*dt,
                       lower_contact=readings[:,:-2].max(initial=0.),curve=view[::20])
