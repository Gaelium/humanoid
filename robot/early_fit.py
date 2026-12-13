"""F39g. Can the earlier second engagement fit the opposed pin cartridge?"""
from math import sqrt,cos,sin,hypot
import numpy as np

from .hub_cell import (Cell,STOPS,TOL,CATALOG,PITCH,LOST,KNEE,PIN,CHANNEL,STATIC_N,
                       CONTACT_X,BRG_X,ORIGIN,force_coefficient,layout,combinations,rates)
from .hub_calibration import measured,interpolate,KNOTS,ERRORS
from .ledger import digest,canonical
from .series import SPRINGS

SHELL=25.37
EARLY=1.195
STOP_TOL=.05


def law(c):
    return SPRINGS["middle" if c["profile"]=="middle" else "early"]


def start(c):
    return KNEE if c["profile"]=="middle" else EARLY


def radii(c):
    if c["profile"] in ("gap","middle"):
        return layout(c)
    if c["profile"]!="retune":
        raise ValueError("Unknown spring arrangement")
    low=law(c).travel(2.3)*1000./PITCH
    high=law(c).travel(36.)*1000./PITCH
    k=rates(c)
    a=sqrt(2.3/(k[0]*force_coefficient(low,LOST)))
    remaining=36.-k[0]*a*a*force_coefficient(high,LOST)
    b=sqrt(remaining/(k[1]*force_coefficient(high,start(c))))
    return np.rint([a*20.,b*20.])/20.


class Physical(Cell):
    def __post_init__(self):
        super().__post_init__()
        self.r=radii(self.c)+.05*self.variation[:,2:4]
        self.start[:,1]=start(self.c)+.025*self.variation[:,5]
        self.gap=self.r*np.sin(self.start/PITCH)


def walls(g):
    """Separating planes in the transverse section through both pin tracks."""
    angle=(g.c["stop"]+STOP_TOL)/PITCH
    window=17.*sin(angle)+PIN
    neck=np.array([1.8,2.25])
    head=g.gap+PIN
    r=g.r
    half=.5*CHANNEL
    # Spring pockets never see the back side of the stop window, or
    # their opposite. Radial edges need independent checks.
    return dict(outer=SHELL-g.size().max(axis=1)+1.,
                bore=(np.minimum(np.hypot(r-half,head),r-neck)-10.4).min(axis=1),
                throat=(np.sqrt((r-PIN)**2-head**2)-r+neck).min(axis=1),
                floor=(half-r*(1.-cos(angle))-PIN).min(axis=1),
                plate=(21.50-r-PIN).min(axis=1),
                horn=(r-PIN-9.9).min(axis=1),
                stop=(r-half-window).min(axis=1),
                inside=np.full(len(r),17.*cos(angle)-PIN-14.3),
                edge=np.full(len(r),SHELL-hypot(18.8,window)))


def hardware(g):
    c=g.c
    peak=g.inverse(36.)
    current=g.stroke(peak)*g.k
    exert=g.stroke(g.start[:,1])*g.k
    side=np.maximum(abs(current[:,0]-current[:,1]),abs(exert[:,0]-exert[:,1]))
    bearing=side*np.hypot(1.,g.mu)*(BRG_X[1]-CONTACT_X)/(BRG_X[1]-BRG_X[0])
    compression=(g.stroke(peak)/g.available).max(axis=1)
    room=c["stop"]-STOP_TOL-peak
    latest=c["stop"]+STOP_TOL
    clearance=(g.available-g.stroke(latest)).min(axis=1)
    at_limit=g.reaction(latest)
    dims=walls(g)
    clear=np.minimum.reduce([v for k,v in dims.items() if k not in ("bore","outer")])
    flags=dict(outer=dims["outer"]<1.,bore=dims["bore"]<1.,sweep=clear<=0.,
               bearing=bearing>.5*STATIC_N,compression=compression>.80,coil=clearance<=0.,
               stroke=room<.10-1.e-10)
    allowed=clearance>0.
    return flags,dict(travel_mm=max(peak),stroke_reserve_mm=min(room),coil_mm=min(clearance),
                      min_mm={k:v.min() for k,v in dims.items()},bearing_N=max(bearing),
                      stop_N=max(at_limit[allowed],default=None),valid_stop=sum(allowed),
                      compression=max(compression))


def limits(cell):
    scope=np.array(STOPS)
    fraction=np.array(TOL)
    floor=scope*(1.-fraction)
    ceil=np.minimum(36.,scope*(1.+fraction))
    return tuple(np.column_stack([cell.inverse(f) for f in loads]) for loads in (floor,ceil))


def evaluate(c,reference=None):
    g=Physical(c,combinations())
    nominal=Physical(c,np.zeros((1,7)))
    issues,result=hardware(g)
    basic,base=hardware(nominal)
    if reference is None:
        lo,hi=measured(g,-1.),measured(g,1.)
        a,b=map(interpolate,(lo,hi))
    else:
        lo,hi=reference.readings(g)
        a,b=reference.interpolate(lo,hi,STOPS)
    errors=np.minimum.reduce([np.min(lo[:,1:]-hi[:,:-1],axis=1),lo[:,0],
                              c["stop"]-STOP_TOL-hi[:,-1]])
    left,right=limits(g)
    assert np.all(a<b)
    slack=np.minimum(a-left,right-b)
    floor=slack.min(axis=1)
    j=np.unravel_index(np.argmin(slack),slack.shape)
    mechanical=np.logical_or.reduce(list(issues.values()))
    issues["calibration"]=errors<=0.
    issues["force"]=floor<.025
    # Reject a nominal violation even if a tolerance corner masks it.
    issues["nominal"]=np.full(len(g.r),any(mask[0] for mask in basic.values()))
    valid=(~mechanical)&(errors>0.)&(~issues["nominal"])
    ideal=np.array([1000.*law(c).travel(t) for t in STOPS])
    forces=np.column_stack([g.reaction(x) for x in ideal])
    uncal=((left<=ideal)&(ideal<=right)).all(axis=1)
    extra={} if reference is None else reference.sweep(g,lo,hi)
    return dict(result,**extra,nominal=base,nominal_fail=[k for k,v in basic.items() if v[0]],
                gaps_mm=nominal.gap[0],radii_mm=radii(c),
                uncalibrated=(uncal&~mechanical).sum(),uncal_force=uncal.sum(),
                uncal_min_N=forces.min(axis=0),uncal_max_N=forces.max(axis=0),
                good_hardware=(~mechanical).sum(),ordered=min(errors),slack_um=1000.*floor.min(),
                worst_load_N=STOPS[j[1]],corner=j[0],
                acceptable=[(valid&(floor>=e)).sum() for e in ERRORS],
                passed=(valid&(floor>=.025)).sum(),misses={k:v.sum() for k,v in issues.items()})


def solve(c,row,capture=None):
    m=evaluate(c)
    flags=[k for k,v in m["misses"].items() if v]
    asset=dict(source=ORIGIN,radii=m["radii_mm"].tolist(),gap=m["gaps_mm"].tolist(),
               travel=c["stop"],tolerance=STOP_TOL,springs=[CATALOG[c[k]] for k in ("first","second")],
               shell=SHELL,calibration=KNOTS)
    assert (not flags)==(m["passed"]==128)
    row.update(assets_sha256=digest(canonical(asset).encode()),metrics=m,
               outcome="fail" if flags else "pass",cause="mechanical" if flags else "none",events=flags)
