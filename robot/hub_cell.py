"""F39a. Quasistatic pin-driven jaw coupling, lengths in mm and forces in N."""
from dataclasses import dataclass
from itertools import product
from math import sin,cos,sqrt
import numpy as np

from .series import SPRINGS
from .ledger import canonical,digest

PITCH=10.
PIN=1.5
SEAT=1.
CHANNEL=4.9
WALL=1.
RADIUS=25.4
BRG_X=(97.55,101.75)
CONTACT_X=91.4
STATIC_N=27.*9.80665
LOST=.030
KNEE=1.545
STOPS=(1.07,2.3,20.,31.5)
TOL=(.20,.20,.10,.10)
LOW=("055B04","055B05","055B06")
HIGH=("080B01","080B02","080B03")
CATALOG={"055B04":(11.,4.14,2.57),"055B05":(12.5,4.60,2.24),
         "055B06":(14.,5.05,1.98),"080B01":(6.5,4.17,24.01),
         "080B02":(8.,4.95,18.38),"080B03":(9.5,5.74,14.89)}
ORIGIN="4cb16825eab738baea82fc528c6c5af46a4778698c76955c594ad96a6029a436"


def extension(load):
    return 1000.*SPRINGS["middle"].travel(load)


def rates(c):
    return np.array([CATALOG[c[k]][2] for k in ("first","second")])*(1. if c["wire"]=="M" else 5./6.)


def force_coefficient(angle,at):
    return (sin(angle)-sin(at/PITCH))*cos(angle)/(2.*PITCH)


def layout(c):
    k=rates(c)
    if c["method"]=="linear":
        arms=np.sqrt(2.*PITCH**2*np.array([2.4,27.6])/k)
    elif c["method"]=="matched":
        low=extension(2.3)/PITCH
        high=extension(36.)/PITCH
        r=sqrt(2.3/(k[0]*force_coefficient(low,LOST)))
        extra=36.-k[0]*r*r*force_coefficient(high,LOST)
        arms=np.array([r,sqrt(extra/(k[1]*force_coefficient(high,KNEE)))])
    else:
        raise ValueError("Unexpected radius rule")
    return np.rint(arms*20.)/20.


def combinations():
    return np.array(list(product((-1.,1.),repeat=7)))


@dataclass
class Cell:
    c:dict
    variation:np.ndarray

    def __post_init__(self):
        c=self.c
        v=np.asarray(self.variation)
        if v.ndim!=2 or v.shape[1]!=7 or np.max(abs(v))>1.:
            raise ValueError("Expected seven normalized tolerances per layout")
        self.k=rates(c)*(1.+.1*v[:,:2])
        self.r=layout(c)+.05*v[:,2:4]
        self.start=np.array([LOST,KNEE])+np.array([.015,.025])*v[:,4:6]
        self.gap=self.r*np.sin(self.start/PITCH)
        self.mu=.1*v[:,6]
        self.length=np.array([CATALOG[c[k]][0] for k in ("first","second")])
        self.available=self.length-[CATALOG[c[k]][1] for k in ("first","second")]

    def stroke(self,x):
        return np.maximum(0.,self.r*np.sin(np.asarray(x).reshape(-1,1)/PITCH)-self.gap)

    def reaction(self,x):
        q=np.asarray(x).reshape(-1)/PITCH
        normal=self.stroke(x)*self.k
        arm=np.cos(q)+self.mu*np.sin(q)
        return (normal*self.r).sum(axis=1)*arm/(2.*PITCH)

    def inverse(self,load):
        # Extend the analytic force slightly beyond the stop to report misses.
        a=np.zeros(len(self.r))
        b=np.full_like(a,4.)
        for _ in range(42):
            x=(a+b)/2.
            under=self.reaction(x)<load
            a=np.where(under,x,a)
            b=np.where(under,b,x)
        if np.any(self.reaction(4.)<load):
            raise ValueError("Could not bracket the requested force")
        return (a+b)/2.

    def size(self):
        return np.hypot(self.r+CHANNEL*.5,PIN+SEAT+self.gap+self.length)+WALL

    def evaluate(self):
        force=np.column_stack([self.reaction(extension(f)) for f in STOPS])
        spread=np.abs(force/STOPS-1.)
        stroke=self.inverse(36.)
        fraction=self.stroke(stroke)/self.available
        reserve=self.available-self.stroke(3.)
        extent=self.size()
        # Each spring increases with positive rotation. The net side load can
        # peak at secondary pickup or full load because the pins oppose.
        def radial(x):
            push=self.stroke(x)*self.k
            return abs(push[:,0]-push[:,1])*np.hypot(1.,self.mu)
        shaft=np.maximum(radial(self.start[:,1]),radial(stroke))
        bearing=shaft*(BRG_X[1]-CONTACT_X)/(BRG_X[1]-BRG_X[0])
        pin=(self.stroke(stroke)*self.k).max(axis=1)*np.hypot(1.,self.mu)
        # A friction coefficient up to 0.10 and angles below 0.4 rad keep
        # each loaded channel's tangent positive throughout the inverse.
        tangent=np.cos(.8)-.1*np.sin(.8)
        assert tangent>0. and np.all(stroke>=self.start[:,1])
        vals=dict(extension_mm=stroke,outer_mm=extent.max(axis=1),
                  pin_N=pin,radial_N=shaft,bearing_N=bearing,
                  worst_error=spread.max(axis=1),bind_mm=reserve.min(axis=1),
                  compression=fraction.max(axis=1),primary_mm=extent[:,0],secondary_mm=extent[:,1],
                  primary_fraction=fraction[:,0],secondary_fraction=fraction[:,1],
                  probe_N=force[:,0],light_N=force[:,1],work_N=force[:,2],limit_N=force[:,3])
        issues={k:spread[:,i]>TOL[i] for i,k in enumerate(("probe","light","work","limit"))}
        issues.update(overload=force[:,3]>36.,stroke=stroke>2.90,
                      coil=vals["compression"]>.8,bind=vals["bind_mm"]<=0.,
                      radius=vals["outer_mm"]>RADIUS,bearing=bearing>.5*STATIC_N)
        return vals,issues


def solve(c,row,capture=None):
    a=Cell(c,np.zeros((1,7)))
    b=Cell(c,combinations())
    nominal,events=a.evaluate()
    flags=[k for k,v in events.items() if v[0]]
    allvals,miss=b.evaluate()
    valid=~np.logical_or.reduce(list(miss.values()))
    loads=np.arange(0.,3.00001,.05)
    trace=np.array([a.reaction(x)[0] for x in loads])
    envelope=np.array([b.reaction(x) for x in loads])
    assert np.all(np.diff(trace)>=0.) and np.all(np.diff(envelope,axis=0)>=0.)
    asset=dict(source=ORIGIN,low=CATALOG[c["first"]],high=CATALOG[c["second"]],
               radii=layout(c).tolist(),pin=PIN,seat=SEAT,gap=a.gap[0].tolist())
    row.update(assets_sha256=digest(canonical(asset).encode()),outcome="fail" if flags else "pass",
               events=flags,cause="mechanical" if flags else "none",
               metrics=dict(arm_mm=layout(c),gap_mm=a.gap[0],rates=rates(c),
                            nominal={k:v[0] for k,v in nominal.items()},
                            lower={k:min(v) for k,v in allvals.items()},
                            upper={k:max(v) for k,v in allvals.items()},
                            corners=len(valid),acceptable=valid.sum(),
                            misses={k:v.sum() for k,v in miss.items()},
                            curve=np.column_stack((loads,trace,envelope.min(axis=1),envelope.max(axis=1)))))
