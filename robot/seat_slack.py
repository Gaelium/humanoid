"""F39n. Unloaded play, restrained preload and static jaw force in N and mm."""
from itertools import product
import numpy as np

from .early_fit import Physical,STOP_TOL
from .hub_cell import BRG_X,CONTACT_X,STATIC_N,TOL,PITCH,STOPS,ORIGIN,CATALOG
from .hub_calibration import LOAD,TRAVEL
from .cell_scale import REQUESTS,Reference,EXTRA
from .ledger import canonical,digest

# The first two signs describe the seats. The following two are free lengths.
# Keep the last seven signs in F39h order so friction pairs remain adjacent.
CORNERS=np.asarray(list(product((-1.,1.),repeat=11)))
FITS={"matched":(0.,0.),"bare":(-45.,45.),"both":(-10.,10.),
      "pressed":(-20.,0.),"clear10":(0.,10.),"clear20":(0.,20.),
      "clear30":(10.,30.),"clear45":(0.,45.)}
LENGTH=(0,50,100)


class Seated(Physical):
    def __post_init__(self):
        signs=np.asarray(self.variation)
        if signs.ndim!=2 or signs.shape[1]!=11 or not np.all(np.abs(signs)<=1.):
            raise ValueError("Expected eleven bounded seat errors")
        self.signs=signs
        self.variation=signs[:,4:]
        super().__post_init__()
        f=self.c["fit"]
        low,high=FITS[f]
        if self.c["free_um"] not in LENGTH:
            raise ValueError("Unknown free length envelope")
        free_error=.001*self.c["free_um"]*signs[:,2:4]
        self.length=self.length+free_error
        self.available=self.available+free_error
        # For a measured fit, a long coil is paired with a long cavity.
        self.seat=.0005*((high+low)+(high-low)*signs[:,:2])
        if f=="bare":
            self.seat-=free_error
        self.start_force=PITCH*np.arcsin((self.gap+np.maximum(0.,self.seat))/self.r)

    def stroke(self,x,*,left=False):
        value=np.asarray(x).reshape(-1,1)
        dx=self.r*np.sin(value/PITCH)-self.gap
        hit=value>self.start if left else value>=self.start
        return np.where(hit,np.maximum(0.,dx-self.seat),0.)

    def reaction(self,x,*,left=False):
        q=np.asarray(x).reshape(-1)/PITCH
        force=self.stroke(x,left=left)*self.k
        return (force*self.r).sum(axis=1)*(np.cos(q)+self.mu*np.sin(q))/(2.*PITCH)


def conditions(g):
    at36=g.inverse(36.)
    room=g.c["stop"]-STOP_TOL-at36
    effort=g.stroke(at36)*g.k
    frac=(g.stroke(at36)/g.available).max(axis=1)
    far=g.c["stop"]+STOP_TOL
    coil=(g.available-g.stroke(far)).min(axis=1)
    def side(x,left):
        p=g.stroke(x,left=left)*g.k
        return np.abs(p[:,0]-p[:,1])
    load=np.maximum.reduce([side(x,left) for x in (*g.start_force.T,at36)
                            for left in (False,True)])
    bearing=load*np.hypot(1.,g.mu)*(BRG_X[1]-CONTACT_X)/(BRG_X[1]-BRG_X[0])
    offset=g.start_force-g.start
    jump=(np.maximum(0.,-g.seat)*g.k*g.r*(np.cos(g.start/PITCH)
          +g.mu[:,None]*np.sin(g.start/PITCH)))/(2.*PITCH)
    return (dict(stroke=room<.10-1.e-10,compression=frac>.80,coil=coil<=0.,bearing=bearing>.5*STATIC_N),
            dict(travel_mm=max(at36),stroke_reserve_mm=min(room),compression=max(frac),
                 coil_mm=min(coil),bearing_N=max(bearing),stop_N=max(g.reaction(far)[coil>0.],default=None),
                 pin_N=effort.max(axis=0),delay_um=offset.max(axis=0)*1000.,jump_N=jump.max(axis=0),
                 seat_um=[g.seat.min()*1000.,g.seat.max()*1000.],
                 onset_mm=[g.start_force.min(axis=0),g.start_force.max(axis=0)]))


def force_range(g,a,b,xerr):
    # Include the unsupported and fully engaged limits in a point interval.
    lo=np.array([g.reaction(x-xerr,left=True) for x in a.T])
    hi=np.array([g.reaction(x+xerr) for x in b.T])
    assert np.all(lo<=hi)
    return lo,hi


def evaluate(c):
    if c["parent_case"]!=14 or c["schedule"]!="wide" or c["profile"]!="gap" or c["stop"]!=2.7:
        raise ValueError("Expected the Early F39h selected cell")
    g=Seated(c,CORNERS)
    flags,m=conditions(g)
    ref=Reference(c["schedule"])
    low,high=ref.readings(g)
    order=np.minimum.reduce([(low[:,1:]-high[:,:-1]).min(axis=1),low[:,0],
                              c["stop"]-STOP_TOL-high[:,-1]])
    flags["calibration"]=order<=0.
    a,b=ref.interpolate(low,high,STOPS)
    target=np.asarray(STOPS)
    limits=target*np.asarray(TOL)
    lo,hi=force_range(g,a,b,EXTRA)
    floor=target-limits
    ceil=np.minimum(36.,target+limits)
    missed=(lo<floor[:,None])|(hi>ceil[:,None])
    flags["force"]=missed.any(axis=0)
    left=np.column_stack([g.inverse(f) for f in floor])
    right=np.column_stack([g.inverse(f) for f in ceil])
    slack=np.minimum(a-left,right-b)
    j=np.unravel_index(np.argmin(slack),slack.shape)
    worst=g.signs[j[0]]
    nominal=np.asarray(STOPS)
    m.update(corners=len(g.r),misses={k:v.sum() for k,v in flags.items()},
             four=(~np.logical_or.reduce(list(flags.values()))).sum(),miss_load=missed.sum(axis=1),
             slack_um=1000.*slack.min(),signs=worst,limiting_N=nominal[j[1]],
             spacing_um=order.min()*1000.,test_lo_N=lo.min(axis=1),test_hi_N=hi.max(axis=1))
    # Split the ramp into bounded blocks to avoid large per-worker arrays.
    envelope=[]
    for commands in np.array_split(REQUESTS,10):
        a,b=ref.interpolate(low,high,commands)
        lo,hi=force_range(g,a,b,EXTRA)
        envelope.append(np.column_stack([lo.min(axis=1),hi.max(axis=1)]))
    curve=np.concatenate(envelope)
    assert np.all(np.diff(curve,axis=0)>=-1.e-10)
    diff=np.maximum(REQUESTS-curve[:,0],curve[:,1]-REQUESTS)
    misses=(diff/REQUESTS>np.interp(REQUESTS,STOPS,TOL))|(curve[:,1]>36.)
    ix=diff.argmax()
    m.update(ramp_missed=misses.sum(),envelope_N=curve,worst_error_N=diff[ix],
             request_N=REQUESTS[ix],peak_N=curve[:,1].max())
    return m,[k for k,v in flags.items() if v.any()]+(["ramp"] if misses.any() else [])


def solve(c,row,capture=None):
    m,flags=evaluate(c)
    source=dict(reference=ORIGIN,springs=[CATALOG[c[k]] for k in ("first","second")],
                loads=REQUESTS.tolist(),error=[LOAD,TRAVEL,EXTRA],seats=FITS[c["fit"]],
                corners=len(CORNERS),schedule=Reference(c["schedule"]).knots.tolist())
    row.update(assets_sha256=digest(canonical(source).encode()),metrics=m,events=flags,
               cause="mechanical" if flags else "none",outcome="fail" if flags else "pass")
