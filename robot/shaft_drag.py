"""Dry output damper sensitivity at one 10 mm pinion. SI unless specified."""
import numpy as np

from .rack import RADIUS

RPM=(0.,3.,10.,20.,30.,40.,50.)
# Rounded 23 degree speed curves. See hardware/drag.md. The 0–3 segment is assumed.
NCM={"201":(0.,.71,1.28,2.,2.52,2.94,3.27),
     "301":(0.,1.08,1.90,3.,3.70,4.22,4.66)}
SPREAD={"201":.6/2.,"301":.8/3.}
NAMES=("peak_N","peak_W","work_J","turns")
SPEED=2.*np.pi*RADIUS/60.


def table(c):
    cfg=c.get("output_drag")
    if cfg is None:
        return np.zeros((1,2))
    if (not isinstance(cfg,dict) or set(cfg)!={"curve","tolerance"} or cfg["curve"] not in NCM
            or cfg["tolerance"] not in (-1,0,1) or "series" not in c or "reflected_kg" in c):
        raise ValueError("Use a registered output torque curve with an equalized series pair")
    kind=cfg["curve"]
    factor=1.+cfg["tolerance"]*SPREAD[kind]
    return np.column_stack((np.array(RPM)*SPEED,factor*np.array(NCM[kind])*.01/(2.*RADIUS)))


def scalar(y,step,points):
    """Independent bisection. y already includes dry loss and base viscosity."""
    if step<0.:
        raise ValueError("Negative update factor")
    mag=abs(y)
    a,b=0.,mag
    for _ in range(54):
        v=.5*(a+b)
        if v+step*np.interp(v,*points.T)>mag:
            b=v
        else:
            a=v
    speed=.5*(a+b)
    return np.copysign(speed,y),np.interp(speed,*points.T)


def reading(stats,slider_mm_s):
    out=dict(zip(NAMES,stats,strict=True))
    if not (np.isfinite(stats).all() and min(stats)>=0.):
        raise ValueError("Invalid passive work")
    out["peak_Nm"]=2.*out["peak_N"]*RADIUS
    out["peak_rpm"]=.001*slider_mm_s/SPEED
    return out
