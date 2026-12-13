"""Compact, read-only first triangle crossing and first pressure-limit events."""
import numpy as np
import warp as wp


@wp.struct
class Buffer:
    step:wp.array(dtype=int)
    first:wp.array2d(dtype=int)
    legacy:wp.array2d(dtype=int)
    triangle:wp.array3d(dtype=wp.vec3)
    deep:wp.array(dtype=int)


def allocate(n=0,k=0):
    a=Buffer()
    a.step=wp.zeros(1,dtype=int)
    a.first=wp.zeros((n,k),dtype=int)
    a.legacy=wp.zeros((n,k),dtype=int)
    a.triangle=wp.zeros((n,k,3),dtype=wp.vec3)
    a.deep=wp.full(k,2147483647,dtype=int)
    return a


def reset(a):
    if a.first.shape[0]:
        a.first.zero_()
        a.legacy.zero_()
        a.triangle.zero_()
        a.deep.fill_(2147483647)


@wp.func
def store(a:Buffer,i:int,k:int,p:wp.vec3,q:wp.vec3,r:wp.vec3,prior:bool):
    # One writer per face / jaw. Zero means never crossed.
    if a.first.shape[0]>0:
        if prior and a.legacy[i,k]==0:
            a.legacy[i,k]=1+a.step[0]
        if a.first[i,k]==0:
            a.first[i,k]=1+a.step[0]
            a.triangle[i,k,0]=p
            a.triangle[i,k,1]=q
            a.triangle[i,k,2]=r


def results(a,tips,dt,order):
    from .section_depth import depth_range
    first=a.first.numpy()
    old=a.legacy.numpy()
    deep=a.deep.numpy()
    triangles=a.triangle.numpy().astype(float)*1000.
    events=[]
    for k,tip in enumerate(tips):
        hit=np.flatnonzero(first[:,k])
        item=dict(tip=k,faces=len(hit),kind=tip.body,
                  pressure_ms=None if deep[k]==2147483647 else 1000*dt*deep[k])
        if tip.body=="stepped":
            previous=old[:,k][old[:,k]>0]
            item.update(legacy_faces=len(previous),
                        legacy_ms=(previous.min()-1)*dt*1000. if len(previous) else None)
        if len(hit):
            i=hit[np.argmin(first[hit,k])]
            step=first[i,k]-1
            h=np.asarray(tip.half,dtype=float)*1000.
            tri=triangles[i,k]
            if tip.body=="stepped":
                from .pad_shape import STRIP,STEP
                from .shoulder_depth import shoulder_range
                d=shoulder_range(tri,h,500.*getattr(tip,"strip_span",STRIP),
                                 1000.*getattr(tip,"cutback",STEP),order)
            else:
                d=depth_range(tri,h,tip.body,order)
            item.update(face=int(i),step=int(step),cross_ms=step*dt*1000.,
                        triangle_mm=tri,half_mm=h,**d)
        events.append(item)
    return events
