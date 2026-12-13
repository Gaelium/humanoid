"""F45a. Optimistic normal-force equilibrium of flat shoe mounts, N and mm."""
from itertools import product
from math import sqrt

import numpy as np

SHORT=134.
LONG=164.
BORE=3.05
MIN_Z=-18.+sqrt(BORE**2-(6.-5.)**2)
LENGTHS={"short":SHORT,"long":LONG}
LOCS={"short":(130.,),"long":(130.,158.)}


def probes():
    for x in (126.,130.,155.,169.,170.,176.,184.):
        zmax=52. if x<=170. else 32.
        for z in (-zmax,0.,zmax) if x in (126.,170.) else (-zmax,-25.,0.,25.,zmax):
            yield x,z


def lower(key,x,z,F,cut):
    """Optimal moment arms in each direction, allowing compression on the box."""
    if F<=0. or key not in LENGTHS:
        raise ValueError("Expected positive compression on a registered joint")
    stop=LENGTHS[key]
    z0=MIN_Z if cut else -19.
    limits=(0.,(126.-x)/(max(LOCS[key])-126.),(x-stop)/(stop-min(LOCS[key])),
            (z0-z)/(11.-z0),(z-19.)/(19.+11.))
    return F*max(limits)


def solve(key,x,z,F,cut=True):
    """Independent optimization over four compressive corners and actual screw centers."""
    from scipy.optimize import linprog
    target=lower(key,x,z,F,cut)
    area=np.array(list(product((126.,LENGTHS[key]),(MIN_Z if cut else -19.,19.))))
    screws=np.array(list(product(LOCS[key],(-11.,11.))))
    n=len(screws)
    unit=np.r_[np.ones(4),-np.ones(n)]
    p=np.vstack((area,screws))
    # Sum Y force and the signed Z and X moment about the wrist origin.
    A=unit*np.vstack((np.ones(len(p)),p[:,0],-p[:,1]))
    w=F*np.array([1.,x,-z])
    c=np.r_[np.zeros(4),np.ones(n)]
    q=linprog(c,A_eq=A,b_eq=w,bounds=(0,None),method="highs",
              options=dict(primal_feasibility_tolerance=1.e-9,dual_feasibility_tolerance=1.e-9))
    if not q.success:
        raise ArithmeticError(q.message)
    residual=abs(A@q.x-w)
    assert abs(q.fun-target)<1.e-6 and residual[0]<=1.e-6 and max(residual[1:])<=1.e-4
    # Dual values certify a lower bound, independent of the particular force split.
    y=q.eqlin.marginals
    assert np.max(A.T@y-c)<=1.e-7 and abs(y@w-target)<1.e-6
    return dict(seat=key,access=cut,x_mm=x,z_mm=z,N=F,compression_N=float(q.x[:4].sum()),
                tension_N=float(q.fun),lever_N=target,minimum_mean_N=target/n,
                pressure_only=target<1.e-7,residual_N=residual[0],residual_Nmm=max(residual[1:]))


def cases():
    for f,cut,key,(x,z) in product((10.,36.),(False,True),LENGTHS,probes()):
        yield solve(key,x,z,f,cut)
