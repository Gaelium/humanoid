"""Compare upper material locations across meshes without influencing contact."""
import numpy as np

from .fingers import distance,matrix,tilt
from .quadrature import samples
from .textile import rectangle

SIDE=73
WIDTH=97
POINTS=SIDE*WIDTH
START=208
END=335


def keys(rest):
    coord=np.asarray(rest)[:,:2]*400.
    grid=np.rint(coord).astype(int)
    if (not np.allclose(coord,grid,atol=1.e-7,rtol=0.) or np.any(grid<0)
            or np.any(grid>=[WIDTH,SIDE])):
        raise ValueError("Expected a regular 2.5 mm comparison grid")
    ids=grid[:,0]*SIDE+grid[:,1]
    if len(np.unique(ids))!=len(ids):
        raise ValueError("Duplicate point on the same sheet")
    return ids


def cartesian(vertices,ids,w):
    return np.einsum("...pdc,pd->...pc",vertices[...,ids,:],w)


def unloaded_grid(sheet,order):
    """Map interpolation stencils to a common material lattice."""
    ids,w,_=samples(sheet,order)
    index=keys(cartesian(sheet.vertices,ids,w))
    if len(index)!=POINTS:
        raise ValueError("Incomplete comparison grid")
    perm=np.argsort(index)
    return ids[perm],w[perm]


def excursion(index,relative,sparse=True):
    """All values refer to the initial point in the specified moving frame."""
    if len(index)==0:
        return dict(count=0,simultaneous_mm=None,individual_mm=None,peak_mm=None,sites=[])
    diff=np.linalg.norm(relative-relative[:1],axis=2)
    worst=diff.max(axis=0)
    result=dict(count=len(index),simultaneous_mm=1000*np.percentile(diff,90,axis=1).max(),
                individual_mm=1000*np.percentile(worst,90),peak_mm=1000*worst.max())
    if sparse:
        result["sites"]=np.column_stack((index,np.rint(1.e6*worst).astype(int)))
    return result


def audit(c,score,cloth,pads,loaded):
    sheet=rectangle(c["mesh"],c["size"],c.get("diagonal","alternate"))
    n=len(sheet.vertices)
    if cloth.shape!=(END-START+1,n,3) or pads.shape!=(END-START+1,2,7):
        raise ValueError("Missing 100 Hz hold frames")
    order={(25,19):4,(49,37):2}[tuple(c["mesh"])]
    ids,w=unloaded_grid(sheet,order)
    locations=cartesian(cloth[0],ids,w)
    nodes=keys(sheet.vertices)
    np.testing.assert_allclose(locations[nodes],cloth[0],atol=1.e-11,rtol=0.)
    initial=np.stack([distance(locations,p,tip) for p,tip in zip(pads[0],score.tips,strict=True)])
    near=initial.min(axis=0)<c["radius"]+.002
    patch=np.flatnonzero(near[nodes])
    np.testing.assert_array_equal(patch,score.patch)
    center=pads[:,:,:3].mean(axis=1)
    v=excursion(nodes[patch],cloth[:,patch]-center[:,None],False)
    if abs((v["simultaneous_mm"] or 0.)-1000*score.tracking)>.001:
        raise ArithmeticError("Vertex reconstruction failed")
    def track(k):
        return cartesian(cloth,ids[k],w[k])
    subset=np.flatnonzero(near)
    grid=excursion(subset,track(subset)-center[:,None])
    out=[]
    for j,tip in enumerate(score.tips):
        active=np.sort(loaded[j])
        if len(np.unique(active))!=len(active) or np.any(active<0) or np.any(active>=POINTS):
            raise ValueError("Bad loaded material index")
        points=track(active)
        rotations=np.stack([matrix(p)@tilt(tip) for p in pads[:,j]])
        relative=np.einsum("tpj,tjk->tpk",points-pads[:,j,None,:3],rotations)
        pad=excursion(active,relative)
        mid=excursion(active,points-center[:,None])
        out.append(dict(pad=pad,mid=mid,nearby=int(near[active].sum())))
    separation=pads[:,1,:3]-pads[:,0,:3]
    return dict(legacy=v,near=grid,loaded=out,frames=len(pads),
                spacing_mm=2.5*order/c["order"],separation_mm=1000*np.linalg.norm(
                    separation-separation[0],axis=1).max(),
                lift_mm=1000*np.ptp(center[:,2]))


class Hold:
    def __init__(self,score):
        self.score=score
        self.x=[]
        self.pads=[]

    def capture(self,j,x,poses):
        frame=j-round(self.score.delay.carry*100)
        if START<=frame<=END:
            if frame-START!=len(self.x):
                raise ValueError("Missed scheduled frame")
            self.x.append(x[-self.score.n:].copy())
            self.pads.append(poses.copy())

    def finish(self,sheet,hand):
        ids=hand.ids.numpy()
        w=hand.weights.numpy()
        flags=hand.follow.numpy()
        base=len(sheet.vertices)-self.score.n
        upper=ids[:,0]>=base
        if not np.all((ids>=base)==upper[:,None]):
            raise ValueError("Mixed layers in pressure samples")
        sites=keys(cartesian(sheet.vertices,ids[upper],w[upper]))
        selected=[sites[flags[upper,j]>.5] for j in range(2)]
        return audit(self.score.c,self.score,np.array(self.x),np.array(self.pads),selected)
