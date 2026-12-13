"""F40c. Diagnostic only, after the original cycle has completed."""
import numpy as np

from . import rim_clearance
from .cad_load import BOUND
from .bus_time import ticks

SPLIT=97.4
HEIGHTS=(24.8,25.,25.2,26.)
NAMES=("thin","nominal","thick","partition")


def cuboid(center,axis,first,last,z,r,h):
    x0=(first+last)*.5-(BOUND[1][0]+BOUND[0][0])*.5
    local=center-np.array([x0*.001,0.,0.])
    half=.001*np.array([.5*(last-first),82.,z])
    return rim_clearance.bounds(local,axis,half,r,h)


def union(rear,front,t):
    out={}
    for key in ("lower","upper"):
        mm=key+"_mm"
        part=int(front[mm]<rear[mm])
        best=(rear,front)[part]
        out[mm]=best[mm]
        out[key+"_s"]=t[best[key+"_index"]]
        out[key+"_part"]=("rear","front")[part]
    out["uncertainty_um"]=1000*(out["upper_mm"]-out["lower_mm"])
    out["samples"]=len(t)
    out["events"]=rim_clearance.flags(out,.002)
    return out


def evaluate(sweep,original,dt):
    if not np.allclose(2000*sweep.half,np.subtract(BOUND[1],BOUND[0]),atol=1.e-9,rtol=0.):
        raise ValueError("Expected the complete guide envelope")
    if not sweep.count:
        return dict(samples=0,events=["no_transfer"])
    data=sweep.data[:sweep.count]
    t=data[:,0]
    if len(t)>1 and np.any(np.abs(np.diff(t)-dt)>1.e-8):
        raise ValueError("Missing sampling interval")
    center,axis=data[:,1:4],data[:,4:]
    rear=cuboid(center,axis,BOUND[0][0],SPLIT,26.,sweep.r,sweep.h)
    boxes={}
    pairs={}
    for name,z in zip(NAMES,HEIGHTS,strict=True):
        front=cuboid(center,axis,SPLIT,BOUND[1][0],z,sweep.r,sweep.h)
        boxes[name]=front
        pairs[name]=union(rear,front,t)
    # The two boxes at original height exactly tile the earlier model.
    test=pairs["partition"]
    if max(test["lower_mm"],original["lower_mm"])>min(test["upper_mm"],original["upper_mm"])+1.e-6:
        raise ArithmeticError("Partition disagrees with full guide")
    for small,large in zip(NAMES,NAMES[1:]):
        if pairs[small]["upper_mm"]+1.e-6<pairs[large]["lower_mm"]:
            raise ArithmeticError("Added material cannot increase the distance")
    # Use the ordered time stamps. Leave gaps in elapsed time visible.
    ix=np.arange(0,len(data),ticks(10000,dt))
    ix=ix[(t[ix]>=68.-1.e-8)&(t[ix]<=71.+1.e-8)]
    return dict(samples=len(data),rear=rear,front=boxes,unions=pairs,
                approach_s_mm_axis=data[ix]*[1.,1000.,1000.,1000.,1.,1.,1.])
