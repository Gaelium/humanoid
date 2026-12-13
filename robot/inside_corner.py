"""Check the intersection of a cloth face with a recessed fingertip erosion."""
import warp as wp
from .penetration import depth


@wp.func
def outer(p:wp.vec3,t:float):
    return p[1]*p[1]+p[2]*p[2]>t*t


@wp.func
def edge(a:wp.vec3,b:wp.vec3,r:float,t:float):
    # Clip a triangle edge to [-r, r] x [0,t] x [0,t].
    d=b-a
    lo=float(0.)
    hi=float(1.)
    for i in range(3):
        mn=wp.where(i==0,-r,0.)
        mx=wp.where(i==0,r,t)
        if wp.abs(d[i])<1.e-14:
            if a[i]<mn or a[i]>mx:
                return False
        else:
            left=(mn-a[i])/d[i]
            right=(mx-a[i])/d[i]
            lo=wp.max(lo,wp.min(left,right))
            hi=wp.min(hi,wp.max(left,right))
    if hi<lo:
        return False
    return outer(a+lo*d,t) or outer(a+hi*d,t)


@wp.func
def through(a:wp.vec3,b:wp.vec3,c:wp.vec3,p:wp.vec3,q:wp.vec3,t:float):
    # Remaining vertices are intersections of a box edge with the triangle.
    # Coplanar intersections are covered by the triangle edges or another
    # incident edge of that same box vertex.
    e=b-a
    f=c-a
    n=wp.cross(e,f)
    delta=q-p
    divisor=wp.dot(n,delta)
    if wp.abs(divisor)<1.e-18:
        return False
    s=wp.dot(n,a-p)/divisor
    if s<0. or s>1.:
        return False
    h=p+delta*s
    if not outer(h,t):
        return False
    u=wp.dot(wp.cross(h-a,f),n)
    v=wp.dot(wp.cross(e,h-a),n)
    return u>=0. and v>=0. and u+v<=wp.dot(n,n)


@wp.func
def seam(a:wp.vec3,b:wp.vec3,c:wp.vec3,r:float,t:float):
    # The maximum of y²+z² occurs at a vertex of this clipped polygon.
    mid=wp.vec3(0.,.5*t,.5*t)
    if depth(a-mid,b-mid,c-mid,wp.vec3(r,.5*t,.5*t))<0.:
        return False
    if edge(a,b,r,t) or edge(b,c,r,t) or edge(c,a,r,t):
        return True
    # Only five of the twelve box edges can be strictly over the threshold.
    if through(a,b,c,wp.vec3(-r,t,t),wp.vec3(r,t,t),t):
        return True
    for i in range(2):
        x=wp.where(i==0,-r,r)
        end=wp.vec3(x,t,t)
        if through(a,b,c,wp.vec3(x,0.,t),end,t) or through(a,b,c,wp.vec3(x,t,0.),end,t):
            return True
    return False


@wp.func
def inside_corner(a:wp.vec3,b:wp.vec3,c:wp.vec3,r:float,w:float,z:float,t:float):
    lo=wp.min(a,wp.min(b,c))
    hi=wp.max(a,wp.max(b,c))
    if hi[2]<=z or lo[2]>z+t or lo[0]>=r-t or hi[0]<=t-r:
        return False
    for i in range(2):
        s=wp.where(i==0,-1.,1.)
        if wp.min(s*lo[1],s*hi[1])<w and wp.max(s*lo[1],s*hi[1])>=w-t:
            u=wp.vec3(a[0],w-s*a[1],a[2]-z)
            v=wp.vec3(b[0],w-s*b[1],b[2]-z)
            l=wp.vec3(c[0],w-s*c[1],c[2]-z)
            if seam(u,v,l,r-t,t):
                return True
    return False
