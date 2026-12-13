"""F41c. Resolve coupling twist using opposed groups of analog optical sensors."""
from math import asin,pi,sin
from itertools import product

import numpy as np

PITCH=10000.  # shaft-equivalent µm/rad
RADIUS=21300.
TRAVEL=2700.
PERIODS=10
LIMIT=25.
RUNOUT=(0.,25.,50.,100.)
SIGNAL=(0.,.0025,.005,.01,.02)
# µs. Age of the newer face, center-to-center skew and spread from center in one face.
DELAYS={"at_rest":(0.,0.,0.),"fast":(70.,20.,5.),"slow":(200.,50.,5.),"miss":(1070.,20.,5.)}
SPEED=.036  # µm/µs at the pitch circle
ADC=1536.  # peak above midpoint of a 12-bit nominal channel


def angles(input_face,periods=PERIODS):
    """Order as physical groups, three readers on each side."""
    center=pi/2. if input_face else 0.
    return center+np.array([0.,pi])[:,None]+(2.*pi/(3*periods))*np.arange(-1,2)


def phase(signal,theta,periods=PERIODS):
    """Independent phases at both triplets. A constant offset per triplet cancels."""
    return (2./3.)*np.sum(signal*np.exp(1j*periods*theta),axis=-1)


def measure(a,b,periods=PERIODS):
    """Reject low contrast instead of reporting a fabricated position at zero."""
    if not (np.all(np.isfinite(a)) and np.all(np.isfinite(b))
            and np.all(np.abs(a)>.50) and np.all(np.abs(b)>.50)):
        raise ValueError("Insufficient or invalid optical signal")
    return np.angle(a*np.conj(b))*(PITCH/periods)


def read(angle,input_face,offset=0j,periods=PERIODS,adc=None):
    theta=angles(input_face,periods)
    local=np.angle(RADIUS*np.exp(1j*theta)-offset)
    c=np.cos(periods*(local-np.asarray(angle)[...,None,None]))
    if adc is not None:
        c=np.rint(c*adc)/adc
    return phase(c,theta,periods)


def allowance(runout,opposed,channel_error,clock,adc=ADC):
    """Conservative displacement error assuming bounds hold at both ends of the spring."""
    if not 0.<=runout<RADIUS or channel_error<0. or adc<=0:
        raise ValueError("Invalid bound")
    u=runout/RADIUS
    n=PERIODS
    age,skew,spread=DELAYS[clock]
    # Opposite samples: mean angular change bounded by half asin(u²).
    # Contrast change 1 - cos(delta) is at most delta² / 2.
    eccentric=(n*.5*asin(u*u)+.5*(n*asin(u))**2) if opposed else n*asin(u)
    timing=SPEED*(2.*age+skew)
    local=n*SPEED*spread/PITCH
    base=eccentric+.5/adc+local
    # Maximum norm over the eight sign corners of the triplet error cube.
    disk=(4./3.)*(base+channel_error)
    if disk>=.5:
        raise ValueError("Cannot guarantee amplitude")
    bound=2*PITCH*asin(disk)/n+timing
    remaining=LIMIT-bound
    max_ac=.75*sin((LIMIT-timing)*n/(2*PITCH))-base
    return dict(lag_um=timing,optical_bound_um=bound-timing,total_um=bound,
                room_um=remaining,max_signal_pct=100*max_ac,within=remaining>=0.,
                unwrap_room_um=pi*PITCH/n-TRAVEL-bound)


def rows():
    for opposed,clock,center,err in product((False,True),DELAYS,RUNOUT,SIGNAL):
        data=allowance(center,opposed,err,clock)
        yield dict(triplets=1+opposed,clock=clock,runout_um=center,signal_pct=round(100*err,6),
                   **{k:round(v,6) if type(v)==float else v for k,v in data.items()})


def grid():
    delta=np.arange(-TRAVEL,TRAVEL+1.,25.)[:,None]
    angle=np.arange(360)[None,:]*pi/180.
    return angle,delta


def sweep():
    angle,delta=grid()
    a=angle+delta/PITCH
    for center in RUNOUT:
        for orientation in np.arange(16 if center else 1)*22.5:
            # Mean centers at opposite offsets. The general bound covers arbitrary bearings.
            offset=center*np.exp(1j*np.deg2rad(orientation))
            left,right=read(a,True,offset,adc=ADC),read(angle,False,-offset,adc=ADC)
            for opposed in (False,True):
                f=lambda x: x.mean(axis=-1) if opposed else x[...,0]
                p,q=f(left),f(right)
                error=np.abs(measure(p,q)-delta)
                index=np.unravel_index(int(error.argmax()),error.shape)
                bound=allowance(center,opposed,0.,"at_rest")["total_um"]
                assert error.max()<=bound+1.e-7
                yield dict(triplets=1+opposed,runout_um=center,bearing_deg=float(orientation),
                           samples=error.size,peak_um=round(float(error.max()),6),
                           above=int((error>LIMIT).sum()),bound_um=round(bound,6),
                           min_ac=round(float(min(np.abs(p).min(),np.abs(q).min())),6),
                           worst_angle_deg=int(index[1]),worst_um=float(delta[index[0],0]))


def alias():
    angle,delta=grid()
    for n in (10,12):
        a=read(angle+delta/PITCH,True,periods=n).mean(axis=-1)
        b=read(angle,False,periods=n).mean(axis=-1)
        err=np.abs(measure(a,b,n)-delta)
        yield dict(periods=n,ambiguous=int((err>LIMIT).sum()),total=err.size,
                   peak_um=round(float(err.max()),6),margin_um=round(pi*PITCH/n-TRAVEL,6))
