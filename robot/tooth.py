"""F39d. A conjugate 20° rack pair in the actual 155 mm jaw, dimensions in mm."""
from functools import lru_cache
from math import pi,tan,sin,cos,acos,sqrt
import numpy as np
from .ledger import digest,canonical
from .jaw_guide import AXIS,STROKE

N=20
PITCH=pi
R=10.
TIP=11.
ROOT=8.75
ALPHA=pi/9
BASE=R*cos(ALPHA)
TAN=tan(ALPHA)
PHASES=720
# Gear coordinates are (y,z). Positive torque opens the lower, positive-y rack.
LIMITS={1:(-20,3),-1:(-10,20)}
BACK=21.2


def sector(play,segments):
    """CCW, starting from the root at the bottom. Equal roll steps."""
    # Deduct one quarter of total lost motion per flank on each component.
    beta=(pi/4.-play/4.)/R+TAN-ALPHA
    roll=np.linspace(0.,sqrt((TIP/BASE)**2-1.),segments+1)
    angle=beta-roll+np.arctan(roll)
    flank=np.column_stack((BASE*np.hypot(1.,roll),angle))
    assert angle[-1]>0 and beta<pi/N
    # Root and addendum caps are also chords, with independently bounded radii.
    root=np.column_stack((np.full(5,ROOT),np.linspace(pi/N,beta,5)))
    first=np.vstack((root,flank))
    cap=np.column_stack((np.full(7,TIP),np.linspace(-angle[-1],angle[-1],9)[1:-1]))
    rings=np.vstack((first*[1.,-1.],cap,first[::-1]))
    r,a=rings.T
    return np.column_stack((r*np.sin(a),-r*np.cos(a)))


def rotate(points,theta):
    return points@np.array([[cos(theta),sin(theta)],[-sin(theta),cos(theta)]])


def pinion(play,segments):
    arc=sector(play,segments)[:-1]
    return np.vstack([rotate(arc,2.*pi*k/N) for k in range(N)])


def rack(play,side):
    """Closed jaw, rack y measured from the pinion center. Ends at root flats."""
    bottom,top=LIMITS[side]
    low=pi/4.+play/4.-1.25*TAN
    high=pi/4.+play/4.+TAN
    assert 0.<low<high<pi/2
    teeth=[(bottom*pi,-11.25)]
    for k in range(bottom,top):
        teeth.extend([(k*pi+low,-11.25),(k*pi+high,-9.),
                      ((k+1)*pi-high,-9.),((k+1)*pi-low,-11.25)])
    teeth.extend([(top*pi,-11.25),(top*pi,-BACK),(bottom*pi,-BACK)])
    return np.array(teeth)*[1.,side]


def end_clearance(error):
    # Cover the entire chord where the largest pinion disk can meet a tooth.
    width=sqrt(TIP*TIP-(9.-error)**2)
    room=75.
    reserve=75.
    for side,(a,b) in LIMITS.items():
        for q in (0.,STROKE):
            y0,y1=a*pi+side*q,b*pi+side*q
            room=min(room,75.-max(abs(y0+AXIS),abs(y1+AXIS)))
            reserve=min(reserve,min(-y0,y1)-width-error)
    return room,reserve


@lru_cache(maxsize=2)
def trace(play,segments,offset_index=0.):
    # Columns for each phase store extrema of clearance to either rack flank.
    # Six neighboring tooth centers are sufficient. All further sectors lie
    # outside the downward cone where the tip could enter either rack.
    q=(np.arange(PHASES)+offset_index)*pi/PHASES
    active=np.arange(-3,3)
    offset=q[:,None]+active[None,:]*pi
    theta=offset[:,:,None]/R
    y,z=sector(play,segments).T
    u=y*np.cos(theta)-z*np.sin(theta)-offset[:,:,None]
    w=y*np.sin(theta)+z*np.cos(theta)
    assert np.min(w[:,:,0])>=-ROOT-1.e-8 and np.min(w[:,:,-1])>=-ROOT-1.e-8
    return u,w


def clearance(play,segments,center,thickness,offset_index=0.):
    """Smallest two signed gaps at each phase for the polygonal tooth.

    At heights between root and tip the open valley is an interval bounded
    by two straight lines. On a clipped gear segment each constraint is affine.
    Therefore check each polygon vertex and each crossing of the tip plane.
    """
    u,w=trace(play,segments,offset_index)
    tip=-9.-center
    root=11.25+center+w.min()
    assert root>0. and tip<-ROOT
    # Valley half-width ends above zero through the entire tested range.
    base=pi/4.+play/4.-thickness
    assert base-1.25*TAN>0. and base+TAN<pi/2
    h=base+(w+10.+center)*TAN
    exposed=w<=tip
    start=w[:,:,:-1]
    stop=w[:,:,1:]
    i,j,k=np.where(exposed[:,:,:-1]!=exposed[:,:,1:])
    t=(tip-start[i,j,k])/(stop[i,j,k]-start[i,j,k])
    y=u[i,j,k]+t*(u[i,j,k+1]-u[i,j,k])
    gaps=[]
    for sign in (-1.,1.):
        gap=np.where(exposed,h+sign*u,np.inf).min(axis=(1,2))
        np.minimum.at(gap,i,base+TAN+sign*y)
        gaps.append(gap)
    return np.column_stack(gaps),root


def check(c):
    b=c["play_mm"]
    n=c["segments"]
    e=c["error_mm"]
    room,end=end_clearance(e)
    nsets=c.get("refine",1)
    dq=pi/(2.*PHASES*nsets)
    dz=TIP*dq/R
    dy=dz+dq
    # The lower bound covers every phase. A horizontal contact witness at
    # a sampled phase remains a witness if the rack tip recedes by dz.
    # Erode vertically before using that bound on the maximum one-way play.
    data=np.empty((4,nsets*PHASES,2))
    root=10.
    for j in range(nsets):
        for i,(radial,side) in enumerate(((-e,e),(e,-e),(-e-dz,e+dy),(e+dz,-e-dy))):
            sample,distance=clearance(b,n,radial,side,j/nsets)
            data[i,j::nsets]=sample
            root=min(root,distance)
    tight,loose,lower,upper=data
    assert np.all(lower<=tight+1.e-9) and np.all(upper>=loose-1.e-9)
    assert np.all(np.isfinite(upper))
    # The previous 45 µm refers to the pitch coordinate on one side.
    combined=.030+upper.max()
    i,j=np.unravel_index(np.argmin(tight),tight.shape)
    return dict(sample_min_um=1000*tight.min(),sample_max_um=1000*loose.max(),
                min_um=1000*lower.min(),max_um=1000*upper.max(),combined_um=1000*combined,
                left_um=1000*lower[:,0].min(),right_um=1000*lower[:,1].min(),
                phase_mm=i*pi/(PHASES*nsets),flank=int(j),root_mm=root,rail_end_mm=room,
                engagement_mm=end,travel_mm=STROKE,phases=PHASES*nsets,
                tight_um=1000*tight[::15*nsets].min(axis=1),loose_um=1000*loose[::15*nsets].max(axis=1))


def solve(c,row,capture=None):
    m=check(c)
    flags=[]
    if m["min_um"]<=0.:
        flags.append("bind" if m["sample_min_um"]<=0. else "uncertified")
    if m["combined_um"]>45.:
        flags.append("play")
    if min(m["root_mm"],m["rail_end_mm"],m["engagement_mm"])<=0.:
        flags.append("travel")
    b=c["play_mm"]
    assets=[pinion(b,c["segments"]),rack(b,1),rack(b,-1)]
    sha=digest(canonical([digest(a.astype("<f8").tobytes()) for a in assets]).encode())
    row.update(outcome="fail" if flags else "pass",events=flags,metrics=m,
               cause="mechanical" if flags else "none",assets_sha256=sha)
