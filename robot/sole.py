"""Pressure and friction integrated across a moving tip, with equal opposite reactions."""
import warp as wp

from .traction import friction
from .penetration import depth


@wp.func
def about_y(x:wp.vec3,theta:float):
    s=wp.sin(theta)
    c=wp.cos(theta)
    return wp.vec3(c*x[0]+s*x[2],x[1],-s*x[0]+c*x[2])


@wp.func
def about_z(x:wp.vec3,theta:float):
    s=wp.sin(theta)
    c=wp.cos(theta)
    return wp.vec3(c*x[0]-s*x[1],s*x[0]+c*x[1],x[2])


@wp.func
def sgn(x:float):
    return wp.where(x<0.,-1.,1.)


@wp.func
def box(p:wp.vec3,h:wp.vec3):
    d=wp.abs(p)-h
    outer=wp.max(d,wp.vec3())
    n=wp.vec3()
    dist=wp.length(outer)
    if dist>1.e-9:
        n=wp.cw_mul(wp.vec3(sgn(p[0]),sgn(p[1]),sgn(p[2])),outer/dist)
    else:
        dist=wp.max(wp.max(d[0],d[1]),d[2])
        if dist==d[0]:
            n[0]=sgn(p[0])
        elif dist==d[1]:
            n[1]=sgn(p[1])
        else:
            n[2]=sgn(p[2])
    return dist,n


@wp.func
def drum(p:wp.vec3,h:wp.vec3):
    spoke=wp.vec3(p[0],0.,p[2])
    radial=wp.length(spoke)-h[0]
    cap=wp.abs(p[1])-h[1]
    a=wp.normalize(spoke)
    b=wp.vec3(0.,sgn(p[1]),0.)
    if radial>0. and cap>0.:
        out=radial*a+cap*b
        return wp.length(out),wp.normalize(out)
    if radial>cap:
        return radial,a
    return cap,b


@wp.func
def intersects_side(a:wp.vec3,b:wp.vec3,r:float,y:float):
    # Clip the edge to the axial slice of the finite cylinder.
    d=b-a
    left=float(0.)
    right=float(1.)
    if wp.abs(d[1])>1.e-12:
        u=(-y-a[1])/d[1]
        v=(y-a[1])/d[1]
        left=wp.max(left,wp.min(u,v))
        right=wp.min(right,wp.max(u,v))
    elif wp.abs(a[1])>y:
        return False
    if left>right:
        return False
    s=wp.clamp(-(a[0]*d[0]+a[2]*d[2])/wp.max(d[0]*d[0]+d[2]*d[2],1.e-20),left,right)
    p=a+s*d
    return p[0]*p[0]+p[2]*p[2]<r*r


@wp.func
def cut_cap(a:wp.vec3,b:wp.vec3,c:wp.vec3,y:float,r:float):
    # On a cap, check the interior of the chord connecting two edges.
    if (a[1]-y)*(b[1]-y)<=0. and (a[1]-y)*(c[1]-y)<=0.:
        if wp.abs(b[1]-a[1])>1.e-12 and wp.abs(c[1]-a[1])>1.e-12:
            u=a+((y-a[1])/(b[1]-a[1]))*(b-a)
            v=a+((y-a[1])/(c[1]-a[1]))*(c-a)
            u[1]=0.
            v[1]=0.
            return intersects_side(u,v,r,1.)
    return False


@wp.func
def crosses_drum(a:wp.vec3,b:wp.vec3,c:wp.vec3,h:wp.vec3):
    r=h[0]
    y=h[1]
    if intersects_side(a,b,r,y) or intersects_side(b,c,r,y) or intersects_side(c,a,r,y):
        return True
    u=b-a
    v=c-a
    denom=u[0]*v[2]-u[2]*v[0]
    if wp.abs(denom)>1.e-16:
        s=(a[2]*v[0]-a[0]*v[2])/denom
        t=(a[0]*u[2]-a[2]*u[0])/denom
        if s>=0. and t>=0. and (s+t)<=1. and wp.abs(a[1]+s*u[1]+t*v[1])<y:
            return True
    for i in range(2):
        plane=wp.where(i==0,-y,y)
        if cut_cap(a,b,c,plane,r) or cut_cap(b,c,a,plane,r) or cut_cap(c,a,b,plane,r):
            return True
    return False


@wp.kernel
def scan(x:wp.array(dtype=wp.vec3d),faces:wp.array(dtype=wp.vec3i),
         center:wp.array(dtype=wp.vec3d),half:wp.array(dtype=wp.vec3),
         shape:wp.array(dtype=int),angles:wp.array(dtype=wp.vec2),bound:wp.array(dtype=wp.vec3),
         limit:float,high:wp.array(dtype=float)):
    i,k=wp.tid()
    t=faces[i]
    a=wp.vec3(x[t[0]]-center[k])
    b=wp.vec3(x[t[1]]-center[k])
    c=wp.vec3(x[t[2]]-center[k])
    q=wp.max(wp.min(wp.min(a,b),c),-wp.max(wp.max(a,b),c))-bound[k]
    if wp.max(q[0],wp.max(q[1],q[2]))<=0.:
        tilt=angles[k]
        u=about_y(about_z(a,-tilt[0]),-tilt[1])
        v=about_y(about_z(b,-tilt[0]),-tilt[1])
        w=about_y(about_z(c,-tilt[0]),-tilt[1])
        if shape[k]==0:
            inset=depth(u,v,w,half[k])
            wp.atomic_max(high,2,inset)
            if inset>limit:
                high[3]=1.
        elif crosses_drum(u,v,w,half[k]-wp.vec3(limit)):
            high[3]=1.


@wp.kernel
def press(clock:wp.array(dtype=int),x:wp.array(dtype=wp.vec3d),v:wp.array(dtype=wp.vec3),
          f:wp.array(dtype=wp.vec3),n:int,ids:wp.array(dtype=wp.vec3i),
          weights:wp.array(dtype=wp.vec3),area:wp.array(dtype=float),
          center:wp.array(dtype=wp.vec3d),speed:wp.array(dtype=wp.vec3),spin:wp.array(dtype=float),
          half:wp.array(dtype=wp.vec3),shape:wp.array(dtype=int),angles:wp.array(dtype=wp.vec2),
          bound:wp.array(dtype=wp.vec3),mu:wp.array(dtype=float),radius:float,
          stiff:float,rho:float,zeta:float,dt:float,slip:wp.array2d(dtype=wp.vec3),
          force:wp.array(dtype=wp.vec3),moment:wp.array(dtype=wp.vec3),signal:wp.array2d(dtype=float),
          high:wp.array(dtype=float)):
    i,k=wp.tid()
    a=ids[i][0]
    b=ids[i][1]
    c=ids[i][2]
    w=weights[i]
    p=w[0]*wp.vec3(x[a]-center[k])+w[1]*wp.vec3(x[b]-center[k])+w[2]*wp.vec3(x[c]-center[k])
    q=wp.abs(p)-bound[k]
    h=wp.vec3()
    if wp.max(q[0],wp.max(q[1],q[2]))<radius:
        tilt=angles[k]
        local=about_y(about_z(p,-tilt[0]),-tilt[1])
        normal=wp.vec3()
        d=float(0.)
        if shape[k]==0:
            d,normal=box(local,half[k])
        else:
            d,normal=drum(local,half[k])
        if d<radius:
            outward=about_z(about_y(normal,tilt[1]),tilt[0])
            omega=about_z(wp.vec3(0.,spin[k],0.),tilt[0])
            rel=w[0]*v[a]+w[1]*v[b]+w[2]*v[c]-speed[k]-wp.cross(omega,p)
            load,h=friction(outward,rel,radius-d,rho*area[i],stiff*area[i],zeta,mu[k],dt,slip[i,k])
            wp.atomic_add(f,a,w[0]*load)
            if w[1]>0.:
                wp.atomic_add(f,b,w[1]*load)
            if w[2]>0.:
                wp.atomic_add(f,c,w[2]*load)
            wp.atomic_sub(force,k,load)
            wp.atomic_sub(moment,k,wp.cross(p,load))
            wp.atomic_add(signal,clock[0],k+(a//n)*center.shape[0],wp.length(load))
            wp.atomic_max(high,0,radius-d)
            wp.atomic_max(high,1,wp.dot(outward,load)/area[i])
    slip[i,k]=h
