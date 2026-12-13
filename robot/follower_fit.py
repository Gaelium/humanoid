"""F39m. Necessary geometry checks for a sliding follower. Dimensions in mm."""
from itertools import product
import numpy as np

from .hub_cell import CATALOG,CHANNEL,PIN,PITCH,LOST
from .early_fit import EARLY,SHELL,STOP_TOL
from .ledger import digest,canonical

COILS=("055B05","080B02")
RADIUS=(14.55,17.9)
START=(LOST,EARLY)
GATES=(.015,.025)
OUTSIDE=1.70
INNER=(1.80,2.25)
WIDTH=4.80
DEPTH=5.30
SIZES=(1.,1.25,1.50)
LENGTHS=(4.88,5.18)
NECKS=((1.70,1.80,1.90),(2.05,2.15,2.25))
ERRORS=(0,15,25,50,100)
SIGNS=np.array(list(product((-1.,1.),repeat=11)))
STOP=(2.70+STOP_TOL)/PITCH


def dimensions(track,inner,thick):
    center=RADIUS[track]
    head=PIN+center*np.sin(START[track]/PITCH)
    free,solid,_=CATALOG[COILS[track]]
    return dict(radius=center,head=head,end=head+thick+free,
                inner=inner,outer=OUTSIDE,solid=solid,free=free)


def diagonal(span,size,thick):
    """Independent planar center rotation. Return first contact in degrees."""
    maximum=np.hypot(size,thick)
    diff=maximum-span
    angle=np.arctan2(thick,size)-np.arccos(np.clip(span/maximum,0.,1.))
    first=np.where(span<=size,0.,np.where(diff<=0.,90.,np.degrees(angle)))
    return diff,first


def field(c):
    k=c["track"]
    t=c["thickness"]
    i=c["inner"]
    if (k not in (0,1) or t not in SIZES or i not in NECKS[k]
            or c["length"] not in LENGTHS or c["error_um"] not in ERRORS):
        raise ValueError("Unknown follower comparison")
    dim=dimensions(k,i,t)
    r=dim["radius"]
    pin=r+.050*SIGNS[:,0]
    rad=PIN+.005*SIGNS[:,1]
    d=c["error_um"]*.001
    a,b,h,H,w,z,dt,dw,dz=SIGNS.T[2:]*d
    head=dim["head"]+a
    end=dim["end"]+b
    inside=i+h
    outside=OUTSIDE+H
    slot=CHANNEL+w
    cap=DEPTH+z
    thick=t+dt
    width=WIDTH+dw
    length=c["length"]+dz
    # Compare the inner corner to the complete circular pin sweep.
    # The nearest angle points from the shaft directly toward that corner.
    angle=np.arctan2(head,r-inside)
    assert np.max(angle)<=STOP
    throat=pin-np.hypot(head,r-inside)-rad
    roof=r+outside-pin-rad
    floor=pin*np.cos(STOP)-rad-(r-.5*slot)
    start=PITCH*np.arcsin((head-rad)/pin)
    uptake=np.abs(start-START[k])
    # The shoe may ride either wall. The distance from the channel
    # center to the opposite edge then falls to width - slot/2.
    overlap=width-slot*.5
    air=end-thick-rad-pin*np.sin(STOP)-dim["solid"]
    rim=SHELL-np.hypot(r+slot*.5,end)
    lash=end-head-thick-dim["free"]
    side,phi=diagonal(slot,width,thick)
    axial,psi=diagonal(cap,length,thick)
    margins=dict(side_clear=slot-width-.04,axial_clear=cap-length-.04,
        lip_inner=overlap-inside-.10,lip_outer=overlap-outside-.10,
        pin_inner=throat-.05,pin_outer=roof-.05,pin_floor=floor-.05,
        wall=rim-1.,solid=air,uptake=GATES[k]-uptake,turn_side=side,turn_axial=axial)
    extra=dict(side_angle=phi,axial_angle=psi,seat=lash,trigger=start)
    return dim,margins,extra


def evaluate(c):
    geom,field_values,extra=field(c)
    margins={k:float(min(v)) for k,v in field_values.items()}
    flags=[]
    rejected=np.zeros(len(SIGNS),bool)
    for k,u in field_values.items():
        fails=(u<=1.e-10) if k in ("turn_side","turn_axial","solid") else (u< -1.e-10)
        if fails.any():
            flags.append(k)
            rejected|=fails
    critical=min(margins,key=margins.get)
    worst=int(field_values[critical].argmin())
    keep=min(v for k,v in margins.items() if k.startswith(("lip_","pin_")))
    m=dict(corners=len(SIGNS),failed=int(rejected.sum()),head=geom["head"],end=geom["end"],
           margins=margins,minimum=margins[critical],index=worst,limiting=critical,
           pin_lip_room=keep,limits={k:[v.min(),v.max()] for k,v in extra.items()})
    return m,flags


def solve(c,row,capture=None):
    m,flags=evaluate(c)
    row.update(metrics=m,events=flags,assets_sha256=digest(canonical([PIN,CHANNEL,START,RADIUS,COILS,
          WIDTH,DEPTH,OUTSIDE,SHELL,GATES,STOP]).encode()),outcome="fail" if flags else "pass",
          cause="mechanical" if flags else "none")
