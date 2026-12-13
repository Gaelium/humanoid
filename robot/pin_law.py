"""F39o. Instantaneous circular pin transmission, SI throughout."""
from dataclasses import dataclass
from functools import lru_cache
from math import sin,cos,asin,copysign

PITCH=.010
RADII=(.01455,.01790)
TOUCH=(.000030,.001195)
RATES=(2240.,18380.)
DAMPING=18.
# Cavity clearance after fitting the spring (µm), rate scale and sliding friction.
FITS={"zero":(0.,1.,0.),"center":(22.5,1.,0.),"clear":(45.,1.,0.),
      "drag":(22.5,1.,.10),"soft":(45.,.9,.10),"hard":(0.,1.1,.10)}


# Extra signed screens for F39p. gap, rate ratio, friction and geometry sign.
# A positive sign is a larger pin orbit with earlier take-up on both tracks.
SORTED={"bin_low":(45.,.95,.10,0.),"bin_high":(0.,1.05,.10,0.),
        "dim_low":(45.,.95,.10,-1.),"dim_high":(0.,1.05,.10,1.),
        "opp_low":(0.,.95,.10,-1.),"opp_high":(45.,1.05,.10,1.)}


def configuration(key):
    """Rate, radius, shoulder and residual clearance can vary independently."""
    if key in FITS or key in SORTED:
        gap,scale,mu,radii,takeup=geometry(key)
        return ((gap,gap),(scale,scale),mu,radii,takeup)
    if isinstance(key,str) and len(key)==10 and key[:2] in ("t_","u_"):
        if set(key[2:4])-set("01234") or set(key[4:])-set("012"):
            raise ValueError("Invalid intermediate track")
        errors=tuple(int(x)-2 for x in key[2:4])
        if errors[0]*errors[1]>0:
            raise ValueError("Coils must straddle nominal")
        rate=tuple(1.+.025*x for x in errors)
        v=tuple(int(i)-1 for i in key[4:])
        radii=tuple(r+.00005*x for r,x in zip(RADII,v[:2],strict=True))
        takeup=(TOUCH[0]+v[2]*.000015,TOUCH[1]+v[3]*.000025)
        if key.startswith("t_"):
            gaps=tuple(22.5*(1.+x) for x in v[4:])
        else:
            gaps=tuple(22.5-12.5*x+10.*z for x,z in zip(v[2:4],v[4:],strict=True))
        return gaps,rate,.10,radii,takeup
    if not isinstance(key,str) or len(key)!=10 or key[:2]!="w_" or set(key[2:])-{"0","1"}:
        raise ValueError("Unregistered pin assembly")
    v=tuple(2*int(i)-1 for i in key[2:])
    rate=tuple(1.+.05*x for x in v[:2])
    radii=tuple(r+.00005*x for r,x in zip(RADII,v[2:4],strict=True))
    takeup=(TOUCH[0]+v[4]*.000015,TOUCH[1]+v[5]*.000025)
    gaps=tuple((5. if v[4+i]>0 else 40.)+5.*v[6+i] for i in range(2))
    return gaps,rate,.10,radii,takeup


def geometry(key):
    if key in FITS:
        gap,scale,mu=FITS[key]
        return gap,scale,mu,RADII,TOUCH
    gap,scale,mu,sgn=SORTED[key]
    radii=tuple(r+sgn*.00005 for r in RADII)
    takeup=(TOUCH[0]-sgn*.000015,TOUCH[1]-sgn*.000025)
    return gap,scale,mu,radii,takeup


@dataclass(frozen=True)
class Track:
    radius:float
    stiffness:float
    angle:float

    @property
    def takeup(self):
        return PITCH*self.angle

    @property
    def linear(self):
        return self.stiffness*(self.radius/PITCH)**2

    def secant(self,theta,arm):
        # (sin(theta)-sin(angle))/(theta-angle), including both endpoints.
        h=.5*(theta-self.angle)
        sinc=1. if h==0. else sin(h)/h
        return self.linear*arm*cos(.5*(theta+self.angle))*sinc

    def torque(self,theta,arm):
        compression=self.radius*max(0.,sin(theta)-sin(self.angle))
        return self.stiffness*compression*self.radius*arm


class Pin:
    def __init__(self,key):
        gaps,rates,self.mu,radii,takeup=configuration(key)
        self.parts=tuple(Track(r,scale*k,asin(sin(z/PITCH)+1.e-6*gap/r))
                         for r,k,z,gap,scale in zip(radii,RATES,takeup,gaps,rates,strict=True))

    def load(self,distance):
        theta=abs(distance)/PITCH
        return sum(p.torque(theta,cos(theta)) for p in self.parts)/ (2.*PITCH)

    @lru_cache(maxsize=256)
    def travel(self,force):
        # This instance must always be the same nominal controller.
        if force==0.:
            return 0.
        lo,hi=0.,.003
        if abs(force)>self.load(hi):
            raise ValueError("Unbracketed static force")
        for _ in range(48):
            mid=(lo+hi)*.5
            if self.load(mid)<abs(force):
                lo=mid
            else:
                hi=mid
        return copysign(.5*(lo+hi),force)

    def apply(self,stretch,rate,stiffness,first,second):
        theta=abs(stretch)/PITCH
        if theta>.5:
            raise ArithmeticError("Drive beyond the usable pin arc")
        # Sliding resistance opposes increasing or decreasing spring energy.
        arm=cos(theta)
        if rate:
            arm+=copysign(self.mu,stretch*rate)*sin(theta)
        a,b=self.parts
        stiffness[first]=a.secant(theta,arm)
        stiffness[second]=b.secant(theta,arm)
        # Direct virtual-work estimate is independent of the secants in MuJoCo.
        per_slide=(a.torque(theta,arm)+b.torque(theta,arm))/(2.*PITCH)
        return -copysign(per_slide,stretch)-DAMPING*rate


CENTER=Pin("center")
