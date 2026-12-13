"""Bound positive intrusion into the union of an R8 nose and a wider heel, in mm."""
import numpy as np
from .section_depth import depth_range


def clearance(points,half,width,cutback):
    """Interior distance to the complement. Exterior values indicate sign only."""
    x,y,z=np.asarray(points,dtype=float).T
    r,length,high=half
    dy=width-abs(y)
    dz=z+high-cutback
    seam=np.where(np.maximum(dy,dz)>0.,np.hypot(np.maximum(dy,0.),np.maximum(dz,0.)),
                  np.maximum(dy,dz))
    side=r-np.hypot(x,np.minimum(z+high-r,0.))
    return np.minimum(np.minimum(side,length-abs(y)),np.minimum(high-z,seam))


def clip(poly,slack):
    """Sutherland-Hodgman in barycentric coordinates, including degenerate edges."""
    result=[]
    a=poly[-1]
    da=a@slack
    for b in poly:
        db=b@slack
        if (da>=0.)!=(db>=0.):
            result.append(a+da/(da-db)*(b-a))
        if db>=0.:
            result.append(b)
        a,da=b,db
    return result


def heel_witness(tri,half,width,cutback,depth):
    """Test one depth level above the base of the narrow end.

    Split on the sign of y. On each side D = hypot(max(0,w-|y|),z-z0)
    is convex on z >= z0. Its maximum subject to the linear constraints
    occurs at a vertex of the clipped triangle. This also covers y > w.
    """
    r,length,high=half
    x,y,z=tri.T
    # Give the enclosing clips a 1e-10 mm allowance. Re-evaluate any
    # returned witness in the original solid when setting the lower bound.
    for sy in (y,-y):
        poly=list(np.eye(3))
        for plane in (sy,z+high-cutback,high-depth-z,r-depth-x,r-depth+x,length-depth-sy):
            poly=clip(poly,plane+1.e-10)
            if not poly:
                break
        if poly:
            d=np.hypot(np.maximum(width-np.array(poly)@sy,0.),
                       np.maximum(np.array(poly)@(z+high-cutback),0.))
            if d.max()+1.e-10>=depth:
                return poly[d.argmax()]
    return None


def shoulder_range(triangle,half,width,cutback,order,tol=1.e-5):
    """Bracket the maximum positive intrusion. The narrow part handles the arc."""
    tri=np.asarray(triangle,dtype=float)
    r,length,high=half
    if not (0.<width<length and r<cutback<2.*high and 1.e-7<=tol<=.01):
        raise ValueError("Incompatible strip width, depth or tolerance")
    narrow=depth_range(tri,[r,width,high],"round",order,tol*.5)
    samples=np.array([[i,j,order-i-j] for i in range(order+1) for j in range(order+1-i)])/order
    values=clearance(samples@tri,half,width,cutback)
    pos=values.argmax()
    bary=samples[pos]
    low=values[pos]
    def improve(point):
        nonlocal low,bary
        p=np.maximum(point,0.)
        p=p/p.sum()
        value=clearance(p@tri,half,width,cutback)
        if value>low:
            low,bary=value,p
    improve(narrow["barycentric"])
    # Distances in the rounded strip below the root equal the narrow
    # solution. Above it, the true solid can only increase that depth.
    # Search the latter part without assuming a convex erosion.
    left,right=0.,r
    for step in range(64):
        if right-left<tol*.5:
            break
        d=(left+right)*.5
        p=heel_witness(tri,half,width,cutback,d)
        if p is None:
            right=d
        else:
            improve(p)
            left=d
    upper=max(narrow["upper_mm"],right)
    low=max(low,0.)
    if low>upper+1.e-8 or upper-low>tol:
        raise ArithmeticError("Inconsistent stepped finger bracket")
    return dict(lower_mm=max(0.,low-1.e-8),upper_mm=upper+1.e-8,
                steps=step+narrow["steps"],sampled_mm=values[pos],
                barycentric=bary,local_mm=bary@tri,half_strip_mm=width,cutback_mm=cutback)
