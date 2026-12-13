"""Bound cloth midsurface intrusion into a round finger, in local millimeters."""
import numpy as np
from scipy.optimize import linprog


def slack(points,half,kind):
    """Minimum half-space slack. Positive inside. Valid for a flat end or a drum."""
    x,y,z=np.asarray(points,dtype=float).T
    r,length,high=half
    if kind in ("fillet","capsule"):
        core=np.asarray(half)-r
        points=np.asarray(points,dtype=float)
        return r-np.linalg.norm(points-np.clip(points,-core,core),axis=-1)
    if kind not in ("roller","round"):
        raise ValueError("Only convex round fingers have a certificate")
    dz=np.minimum(z+high-r,0.) if kind=="round" else z
    value=np.minimum(length-abs(y),r-np.hypot(x,dz))
    return np.minimum(value,high-z) if kind=="round" else value


def depth_range(triangle,half,kind,order,tol=1.e-5):
    """Maximize the smallest slack. Cut with tangents at successive LP optima.

    A feasible barycentric point bounds depth below. The finite set of
    supporting planes encloses the finger and bounds the optimum above.
    Report the bracket explicitly, including the LP feasibility allowance.
    """
    tri=np.array(triangle,dtype=float)
    if tri.shape!=(3,3) or not np.isfinite(tri).all() or order<1 or tol<=0 or min(half)<=0:
        raise ValueError("Invalid triangle, sampling order or shape")
    r,length,high=half
    center=r-high if kind=="round" else 0.
    samples=np.array([[i,j,order-i-j] for i in range(order+1) for j in range(order+1-i)])/order
    values=slack(samples@tri,half,kind)
    pos=np.argmax(values)
    low=values[pos]
    bary=samples[pos]
    x,y,z=tri.T
    if kind in ("fillet","capsule"):
        planes=[length-y,length+y,r-x,r+x,high+z,high-z]
    else:
        planes=[length-y,length+y,r-x,r+x,r+z-center,high-z if kind=="round" else r-z]
    for turn in range(50):
        A=np.column_stack((-np.array(planes),np.ones(len(planes))))
        result=linprog([0.,0.,0.,-1.],A_ub=A,b_ub=np.zeros(len(planes)),A_eq=[[1.,1.,1.,0.]],
                       b_eq=[1.],bounds=[(0.,1.)]*3+[(None,None)],method="highs",
                       options={"primal_feasibility_tolerance":1.e-9,"dual_feasibility_tolerance":1.e-9})
        if not result.success:
            raise ArithmeticError(result.message)
        p=np.clip(result.x[:3],0.,1.)
        p=p/p.sum()
        local=p@tri
        # Any convex combination of the plane slacks bounds their minimum.
        # Its maximum over a triangle is achieved on at least one vertex.
        dual=np.maximum(-result.ineqlin.marginals,0.)
        if dual.sum()==0.:
            raise ArithmeticError("Missing supporting planes")
        high_depth=max((dual/dual.sum())@np.array(planes))
        value=slack(local,half,kind)
        if value>low:
            low,bary=value,p
        if high_depth+1.e-8<low:
            raise ArithmeticError("Inverted bracket")
        if high_depth-low<=tol:
            return dict(lower_mm=low-1.e-8,upper_mm=high_depth+1.e-8,steps=turn+1,
                        sampled_mm=values[pos],barycentric=bary,local_mm=bary@tri)
        if kind in ("fillet","capsule"):
            core=np.asarray(half)-r
            normal=local-np.clip(local,-core,core)
            normal/=np.linalg.norm(normal)
            planes.append(r+np.abs(normal)@core-tri@normal)
            continue
        u=local[0]
        v=local[2]-center
        if kind=="round":
            v=min(v,0.)
        n=np.hypot(u,v)
        if n<1.e-12:
            raise ArithmeticError("No separating tangent")
        planes.append(r-(u*x+v*(z-center))/n)
    raise ArithmeticError("Unresolved fingertip intrusion")
