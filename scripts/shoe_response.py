"""F40l analytical motion from each mass-normalized oscillator, mm."""
from math import pi

import numpy as np

from robot import seat_flex as s


def oscillator(t,w,z):
    """Unit static response to a raised-cosine input, a hold, and a step down."""
    t=np.asarray(t,dtype=float)
    if not 0.<z<1. or w<=0. or np.min(t)<0.:
        raise ValueError("Use positive time and an underdamped mode")
    a=w*z
    d=w*np.sqrt(1.-z*z)

    def free(t,y,v):
        envelope=np.exp(-a*t)
        cs=np.cos(d*t)
        sn=np.sin(d*t)
        b=(v+a*y)/d
        return envelope*(y*cs+b*sn),envelope*(v*cs-(w*w*y+a*v)/d*sn)

    frequency=pi/.020
    B=-.5*w*w/(w*w-frequency*frequency+2j*a*frequency)

    def rise(t):
        phi=B*np.exp(1j*frequency*t)
        y,v=free(t,-.5-B.real,frequency*B.imag)
        return .5+phi.real+y,v-frequency*phi.imag

    y,v=rise(.020)
    u,h=free(.020,y-1.,v)
    return np.where(t<=.020,rise(t)[0],
                    np.where(t<=.040,1.+free(np.maximum(0.,t-.020),y-1.,v)[0],
                             free(np.maximum(0.,t-.040),u+1.,h)[0]))


def motion(c,C,t):
    """Transform the exact modal history back to the three length coordinates."""
    data=s.modes(c["side"],C,c["zeta"])
    steady=np.asarray(C)@s.point(c["x_mm"],c["z_mm"])*c["N"]
    p=np.stack([oscillator(t,w,c["zeta"]) for w in data.omega],axis=0)
    return np.linalg.solve(data.axis,(data.axis@steady)[:,None]*p).T
