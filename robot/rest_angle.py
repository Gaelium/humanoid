"""F26g. A smooth geometric prior from frame zero without extra constraints."""
import numpy as np
from scipy.interpolate import CubicSpline

from .constitutive import hinges
from .textile import marker_indices


def smooth(first,shape):
    """Interpolate along material rows and columns. No time samples enter the fit."""
    x=np.asarray(first,dtype=np.float64)
    if x.shape!=(3,4,3) or not np.isfinite(x).all():
        raise ValueError("Expected exactly one 3 by 4 marker frame")
    ids=marker_indices(shape,x.shape[:2])
    for axis,n in enumerate(shape):
        t=np.linspace(0.,1.,x.shape[axis])
        x=CubicSpline(t,x,axis=axis,bc_type="natural")(np.linspace(0.,1.,n))
    v=x.reshape(-1,3)
    np.testing.assert_allclose(v[ids],first,rtol=0.,atol=1.e-11)
    return v


def angles(ids,x):
    j,k,l,r=x[ids].transpose(1,0,2)
    e=k-j
    length=np.linalg.norm(e,axis=1)
    if np.min(length)<1.e-8:
        raise ValueError("Collapsed reference edge")
    axis=e/length[:,None]
    a=np.cross(axis,l-j)
    b=np.cross(r-j,axis)
    if min(np.linalg.norm(p,axis=1).min() for p in (a,b))<1.e-8:
        raise ValueError("Collapsed reference face")
    return np.arctan2(np.sum(axis*np.cross(a,b),axis=1),np.sum(a*b,axis=1))


def rest(sheet,first,shape,sign):
    if sign not in (-1,0,1) or np.prod(shape)!=len(sheet.vertices):
        raise ValueError("Invalid rest condition or topology")
    vertices=smooth(first,shape)
    a,b,c=vertices[sheet.triangles].transpose(1,0,2)
    cross=np.cross(b-a,c-a)
    area=np.linalg.norm(cross,axis=1)
    if area.min()<1.e-11 or np.min(cross@cross.sum(axis=0))<=0.:
        raise ValueError("Inconsistent reference orientation")
    ids,weights=hinges(sheet)
    phi=angles(ids,vertices)
    limit=np.abs(phi).max()
    if limit>.35:
        raise ValueError("Excessive reference curvature")
    return sign*phi,dict(sign=sign,peak_rad=limit,weighted_rad2=weights@(phi*phi),
                         rms_rad=np.sqrt(np.mean(phi**2)),hinges=len(ids),
                         area_ratio=area.sum()/(2.*sheet.area))
