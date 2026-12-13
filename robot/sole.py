"""Pressure and friction integrated across a moving tip, with equal opposite reactions."""
from typing import Any
import warp as wp
from . import reduction
from . import face_check

from .traction import friction
from .penetration import depth
from .inside_corner import inside_corner
from .pad_shape import STRIP
from .self_touch import bary


SLIM=wp.constant(STRIP*.5)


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
def rounded(p:wp.vec3,h:wp.vec3):
    z=h[0]-h[2]
    if p[2]<z:
        d,n=drum(p-wp.vec3(0.,0.,z),h)
        return d,n
    d,n=box(p,h)
    return d,n


@wp.func
def stepped(p:wp.vec3,h:wp.vec3,heel:float):
    shift=wp.vec3(0.,0.,heel)
    db,nb=box(p-shift,h-shift)
    ds,ns=rounded(p,wp.vec3(h[0],SLIM,h[2]))
    if db<0. and ds<0.:
        toward=wp.vec3(0.,sgn(p[1])*SLIM-p[1],2.*heel-h[2]-p[2])
        inner=-wp.length(toward)
        dx=wp.abs(p[0])-h[0]
        dy=wp.abs(p[1])-h[1]
        dz=p[2]-h[2]
        surface=wp.max(wp.max(dx,dy),wp.max(dz,inner))
        if surface==dx:
            return surface,wp.vec3(sgn(p[0]),0.,0.)
        if surface==dy:
            return surface,wp.vec3(0.,sgn(p[1]),0.)
        if surface==dz:
            return surface,wp.vec3(0.,0.,1.)
        return surface,wp.normalize(toward)
    if db<ds:
        return db,nb
    return ds,ns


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


@wp.func
def swept(p:wp.vec3,h:wp.vec3):
    core=h-wp.vec3(h[0])
    spoke=p-wp.min(wp.max(p,-core),core)
    return wp.length(spoke)-h[0],wp.normalize(spoke)


@wp.func
def capsule_hit(a:wp.vec3,b:wp.vec3,c:wp.vec3,r:float,y:float):
    if crosses_drum(a,b,c,wp.vec3(r,y,r)):
        return True
    for i in range(2):
        center=wp.vec3(0.,wp.where(i==0,-y,y),0.)
        q=bary(center,a,b,c)
        p=q[0]*a+q[1]*b+q[2]*c
        if wp.length_sq(p-center)<r*r:
            return True
    return False


@wp.func
def vertical(p:wp.vec3,y:float):
    return wp.vec3(p[0],p[2],p[1]-y)


@wp.func
def crosses_swept(a:wp.vec3,b:wp.vec3,c:wp.vec3,h:wp.vec3,limit:float):
    # The erosion decreases only the ball radius. The planar core
    # stays fixed. Two horizontal capsules include all four corners.
    r=h[0]-limit
    y=h[1]-h[0]
    z=h[2]-h[0]
    if z==0.:
        return capsule_hit(a,b,c,r,y)
    if depth(a,b,c,wp.vec3(r,y,z))>0.:
        return True
    for i in range(2):
        offset=wp.vec3(0.,0.,wp.where(i==0,-z,z))
        if capsule_hit(a-offset,b-offset,c-offset,r,y):
            return True
        side=wp.where(i==0,-y,y)
        if crosses_drum(vertical(a,side),vertical(b,side),vertical(c,side),wp.vec3(r,z,r)):
            return True
    return False


@wp.kernel
def scan(x:wp.array(dtype=wp.vec3d),faces:wp.array(dtype=wp.vec3i),
         center:wp.array(dtype=wp.vec3d),half:wp.array(dtype=wp.vec3),
         shape:wp.array(dtype=int),angles:wp.array(dtype=wp.vec2),bound:wp.array(dtype=wp.vec3),
         limit:float,high:wp.array(dtype=float),heel:float,trace:face_check.Buffer):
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
        entered=bool(False)
        if shape[k]==0:
            inset=depth(u,v,w,half[k])
            wp.atomic_max(high,2,inset)
            if inset>limit:
                entered=True
        elif shape[k]==1:
            if crosses_drum(u,v,w,half[k]-wp.vec3(limit)):
                entered=True
        elif shape[k]==4:
            entered=crosses_swept(u,v,w,half[k],limit)
        else:
            # Erosion by limit leaves a shorter rectangular part, joined to
            # a coaxial semicircle of the reduced radius. No seam is skipped.
            h=half[k]
            if shape[k]==3:
                root=wp.vec3(0.,0.,heel)
                if depth(u-root,v-root,w-root,h-root)>limit:
                    entered=True
                # Preserve the legacy upper extension. Its low plane starts
                # one limit above the root, leaving a corner to test below.
                inner=wp.vec3(h[0]-limit,SLIM,h[2]-heel-limit*.5)
                mid=root+wp.vec3(0.,0.,limit*.5)
                if depth(u-mid,v-mid,w-mid,inner)>0.:
                    entered=True
                h=wp.vec3(h[0],SLIM,h[2])
            nose=wp.vec3(0.,0.,h[0]-h[2])
            shift=wp.vec3(0.,0.,.5*(h[0]-limit))
            stem=wp.vec3(h[0]-limit,h[1]-limit,h[2]-.5*(h[0]+limit))
            if depth(u-shift,v-shift,w-shift,stem)>0.:
                entered=True
            elif crosses_drum(u-nose,v-nose,w-nose,h-wp.vec3(limit)):
                entered=True
        prior=entered
        if shape[k]==3 and not entered:
            entered=inside_corner(u,v,w,half[k][0],SLIM,2.*heel-half[k][2],limit)
        if entered:
            high[3]=1.
            face_check.store(trace,i,k,u,v,w,prior)


@wp.kernel
def press(clock:wp.array(dtype=int),x:wp.array(dtype=wp.vec3d),v:wp.array(dtype=wp.vec3),
          f:wp.array(dtype=Any),n:int,ids:wp.array(dtype=wp.vec3i),
          weights:wp.array(dtype=wp.vec3),area:wp.array(dtype=float),
          center:wp.array(dtype=wp.vec3d),speed:wp.array(dtype=wp.vec3),spin:wp.array(dtype=float),
          half:wp.array(dtype=wp.vec3),shape:wp.array(dtype=int),angles:wp.array(dtype=wp.vec2),
          bound:wp.array(dtype=wp.vec3),mu:wp.array(dtype=float),radius:float,
          stiff:float,rho:float,zeta:float,dt:float,slip:wp.array2d(dtype=wp.vec3),
          force:wp.array(dtype=Any),moment:wp.array(dtype=Any),signal:wp.array2d(dtype=Any),
          high:wp.array(dtype=float),log:wp.array2d(dtype=Any),follow:wp.array2d(dtype=float),heel:float,
          fault:wp.array(dtype=float),phase_delay:float,trace:face_check.Buffer):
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
        elif shape[k]==1:
            d,normal=drum(local,half[k])
        elif shape[k]==2:
            d,normal=rounded(local,half[k])
        elif shape[k]==4:
            d,normal=swept(local,half[k])
        else:
            d,normal=stepped(local,half[k],heel)
        if d<radius:
            outward=about_z(about_y(normal,tilt[1]),tilt[0])
            omega=about_z(wp.vec3(0.,spin[k],0.),tilt[0])
            rel=w[0]*v[a]+w[1]*v[b]+w[2]*v[c]-speed[k]-wp.cross(omega,p)
            load,h=friction(outward,rel,radius-d,rho*area[i],stiff*area[i],zeta,mu[k],dt,slip[i,k])
            reduction.add(f,a,w[0]*load,fault)
            if w[1]>0.:
                reduction.add(f,b,w[1]*load,fault)
            if w[2]>0.:
                reduction.add(f,c,w[2]*load,fault)
            reduction.add(force,k,-(load),fault)
            reduction.add(moment,k,-(wp.cross(p,load)),fault)
            reduction.level(signal,clock[0],k+(a//n)*center.shape[0],wp.length(load))
            wp.atomic_max(high,0,radius-d)
            if trace.first.shape[0]>0 and radius-d>radius+.0005:
                wp.atomic_min(trace.deep,k,clock[0])
            fn=wp.max(0.,wp.dot(outward,load))
            wp.atomic_max(high,1,fn/area[i])
            # Load-weighted material speed in the moving surface frame.
            # Mark originally loaded quadrature locations without pinning them.
            second=float(clock[0])*dt-phase_delay
            if second>2.06 and second<2.10 and fn>1.e-4:
                follow[i,k]=1.
            vt=wp.length(rel-wp.dot(rel,outward)*outward)
            capped=wp.where(wp.length(load-fn*outward)>=.999*mu[k]*fn,fn,0.)
            if log.shape[0]>1:
                reduction.journal(log,clock[0],k+(a//n)*center.shape[0],wp.vec4(fn,fn*vt,capped,fn*follow[i,k]))
    slip[i,k]=h
