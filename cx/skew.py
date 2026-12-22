"""Nominal interval guard and continuous, independent coordinate-lag enclosure."""
import numpy as np

from . import arc_bound, panel_sweep, trajectory_boxes
from .co_run import require

K = (1,2,4)
EPS = trajectory_boxes.EPS


def variation(q,k):
    """At a tick compare all admissible delays with one common central delay."""
    require(q.ndim==2 and len(q)>1 and k in K and np.isfinite(q).all())
    # Left hold, command, right hold. Window order oldest through current.
    padded = np.pad(q,((k,k),(0,0)),mode="edge")
    ticks = np.lib.stride_tricks.sliding_window_view(padded,k+1,axis=0)
    central = ticks[:,:,k-k//2]
    movement = np.maximum(central-ticks.min(axis=2),ticks.max(axis=2)-central)
    return np.maximum(movement[1:],movement[:-1])


def delayed(nominal,q,k,coeff):
    """Independent native envelope. Nominal entries already include the interval loss."""
    move = variation(q,k)
    require(nominal.shape == (len(q)-1,len(coeff)) and coeff.shape[1] == q.shape[1]
            and np.all(coeff >= 0.) and np.isfinite(coeff).all())
    held = np.pad(nominal,((k//2,k-k//2),(0,0)),mode="edge")
    return held-move@coeff.T


def reference(d,limbs,coeff,weights):
    q = d["q"]
    c,prior = arc_bound.reference(d,limbs,coeff,weights)
    delta = np.abs(np.diff(q,axis=0))
    turns = delta@weights
    tables = []
    for t,(a,b,z) in enumerate((("first","second",d["reference"]),("panel","capsule",limbs))):
        old = prior[t][1]
        gap = np.minimum(z[:-1],z[1:])
        amount = .5*(c[:,d[a]]+c[:,d[b]])+.25*turns[:,None]*(delta@coeff[t].T)
        linear = panel_sweep.intervals(q,z,coeff[t])
        # Use the larger of two independently valid lower bounds.
        new = np.where(gap>0.,np.maximum(linear,gap-(amount+EPS)),linear)
        require(np.all(new <= old) and np.all(new >= linear) and np.isfinite(new).all())
        tables.append([new,*(delayed(new,q,k,coeff[t]) for k in K)])
    return c,[pair[1] for pair in prior],tables


def first_minimum(d,tables):
    """Return local geometry and body indices, never a label guessed from an image."""
    family = int(tables[1].min() < tables[0].min())
    a = tables[family]
    i,j = [int(k) for k in np.unravel_index(a.argmin(),a.shape)]
    keys = (("first","second"),("panel","capsule"))[family]
    pair = [int(d[k][j]) for k in keys]
    return dict(tick=i,ms=i*5,column=j,kind=("boxes","capsule")[family],
                geometry=pair,links=[int(d["links"][p]) for p in pair],mm=float(1000.*a[i,j]))


def witnesses(cpu,gpu,device_gap,host_gap,coeff,q,host_c,device_c,first,second):
    """Locate the prior 12 mm disagreements without changing either operand."""
    cut = trajectory_boxes.BAND
    result = []
    for i,j in zip(*np.where((cpu<cut)!=(gpu<cut)),strict=True):
        a,b = int(first[j]),int(second[j])
        neutral = np.abs(q[i+1]-q[i])
        result.append(dict(tick=int(i),column=int(j),geometry=[a,b],
            host_gap_m=float(host_gap[i:i+2,j].min()),device_gap_m=float(device_gap[i:i+2,j].min()),
            host_bound_m=float(cpu[i,j]),device_bound_m=float(gpu[i,j]),
            host_chord_m=float(host_c[i,a]+host_c[i,b]),device_chord_m=float(device_c[i,a]+device_c[i,b]),
            lever_travel_m=float(coeff[j]@neutral)))
    return result
