"""Analytic side-approach check on linear joint intervals, using independent native poses."""
from itertools import product

import numpy as np

from . import panel_sweep
from .co_run import require


def hinges(joints,q):
    """Free rotation interpolation is deliberately outside this bound."""
    weights = np.zeros(q.shape[1])
    for kind,i in joints:
        if kind == 0:
            require(np.array_equal(q[:,i+3:i+7],np.broadcast_to(q[0,i+3:i+7],(len(q),4))))
        elif kind == 3:
            weights[i] += 1.
        else:
            require(kind == 2)
    return weights


def chords(d):
    """World-space corner and segment-endpoint displacement from independent pose matrices."""
    p,size = d["pose"],d["size"]
    require(p.shape[1:] == (len(size),4,3) and len(p) > 1)
    c = np.zeros((len(p)-1,len(size)))
    capsules = np.zeros(len(size),bool)
    capsules[d["capsule"]] = True
    require(not any(capsules[d[k]].any() for k in ("panel","first","second")))
    for vertex in product([-1.,1.],repeat=3):
        xyz = size*np.asarray(vertex)
        xyz[capsules] = 0.
        xyz[capsules,2] = vertex[2]*size[capsules,1]
        absolute = p[:,:,0]+np.einsum("ngij,gi->ngj",p[:,:,1:],xyz)
        np.maximum(c,np.linalg.norm(np.diff(absolute,axis=0),axis=2),out=c)
    require(np.isfinite(c).all())
    return c


def separation(endpoints,displacement,travel,omega):
    """The original Lipschitz test remains available on every interval."""
    gap = np.minimum(endpoints[1:],endpoints[:-1])
    require(gap.shape == displacement.shape == travel.shape and omega.shape == (len(gap),)
            and np.min(displacement) >= 0. and np.min(travel) >= 0. and np.min(omega) >= 0.)
    penalty = .5*displacement+.25*omega[:,None]*travel
    return gap-np.where(gap>0.,np.minimum(penalty,.5*travel),.5*travel)


def reference(d,arms,coeff,weights):
    delta = np.abs(np.diff(d["q"],axis=0))
    turns = delta@weights
    c = chords(d)
    checks = []
    for a,b,gaps,k in zip(("first","panel"),("second","capsule"),
                           (d["reference"],arms),coeff,strict=True):
        travel = delta@k.T
        prior = panel_sweep.intervals(d["q"],gaps,k)
        tighten = separation(gaps,c[:,d[a]]+c[:,d[b]],travel,turns)
        require(np.all(tighten >= prior-1.e-13) and np.all(tighten <= np.minimum(gaps[:-1],gaps[1:])))
        checks.append((prior,tighten))
    return c,checks
