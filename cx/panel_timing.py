"""Independent timing and stationary plane bounds using native poses and explicit vertices."""
from itertools import product

import numpy as np

from . import skew
from .co_run import require

MS = (0,1,2,5,10,20)


def pairs(d):
    """Require one stationary panel and one moving link in every pair."""
    panels = np.unique(d["panel"])
    ids = d["links"]
    x = d["pose"][0,panels]
    r = x[:,1:]
    require(np.all(ids[panels] == 0) and np.all(d["pose"][:,panels] == x)
            and np.max(np.abs(r @ r.swapaxes(1,2)-np.eye(3))) < 1.e-12
            and np.all(np.linalg.det(r) > 0.) and np.all(ids[d["capsule"]] != 0))
    a,b = d["first"],d["second"]
    take = np.isin(a,panels)
    require(np.all(take != np.isin(b,panels)))
    left,right = np.where(take,a,b),np.where(take,b,a)
    require(np.all(ids[right] != 0))
    return ((left,right),(d["panel"],d["capsule"]))


def faces(d,panel,moving,capsule):
    """For each directed face project all box corners or both capsule endpoints."""
    r = d["pose"][:,moving]
    w = d["pose"][0,panel]
    h = d["size"][moving]
    low = np.full_like(r[:,:,0],np.inf)
    high = -low
    if capsule:
        local = [np.column_stack((np.zeros((len(h),2)),s*h[:,1])) for s in (-1.,1.)]
    else:
        local = [h*np.array(v) for v in product((-1.,1.),repeat=3)]
    for v in local:
        point = r[:,:,0]+np.einsum("ngij,gi->ngj",r[:,:,1:],v)
        rel = np.einsum("gij,ngj->ngi",w[:,1:],point-w[:,0])
        np.minimum(low,rel,out=low)
        np.maximum(high,rel,out=high)
    plus = np.minimum(low[:-1],low[1:])
    minus = -np.maximum(high[:-1],high[1:])
    sep = (np.maximum(plus,minus)-d["size"][panel]).max(axis=2)
    return sep-h[:,0] if capsule else sep


def window(delta,n):
    """Constant continuation has zero slope. Include all adjacent affine pieces."""
    require(n in (0,1,2) and delta.ndim == 2 and len(delta) > 0)
    if not n:
        return delta
    ds = np.pad(delta,((n,n),(0,0)))
    return np.lib.stride_tricks.sliding_window_view(ds,2*n+1,axis=0).max(axis=2)


def reference(d,nominal,coeff,weights):
    delta = np.abs(np.diff(d["q"],axis=0))
    turns = (delta @ weights)[:,None]
    speed = [window(delta,n) for n in range(3)]
    controls = []
    for t,((p,g),prior,c) in enumerate(zip(pairs(d),nominal,coeff,strict=True)):
        f = faces(d,p,g,bool(t))
        plane = f - .25*turns*(delta @ c.T) - skew.EPS
        base = np.where(prior>0.,np.maximum(prior,plane),prior)
        require(np.all(base >= prior) and np.isfinite(base).all())
        rates = [v @ c.T for v in speed]
        tables = [base - (ms/10.)*rates[(ms+9)//10] for ms in MS]
        require(all(np.all(a >= b) for a,b in zip(tables,tables[1:])))
        controls.append(tables)
    return controls


def witness(d,row,nominal,improved):
    old = row["limits"][1]
    w = old["control"]
    t = int(w["kind"]=="capsule")
    i = min(w["tick"],len(d["q"])-2)
    j = w["column"]
    keys = (("first","second"),("panel","capsule"))[t]
    require(old["delay_ms"]==5 and [int(d[k][j]) for k in keys]==w["geometry"])
    return dict(pair=w["geometry"],tick=w["tick"],prior_mm=float(1000.*nominal[t][i,j]),
                nominal_mm=float(1000.*improved[t][0][i,j]),
                centered_5ms_mm=float(1000.*improved[t][MS.index(5)][i,j]))
