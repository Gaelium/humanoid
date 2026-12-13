"""F45c. Unilateral bearing patches and pilot axes on the seated stem."""
from itertools import product

import numpy as np
from scipy.sparse import coo_matrix,csr_matrix,vstack
from scipy.spatial import cKDTree

from hardware.cad import seated_check
from . import seat_balance as eq,solid

LEVELS=(1,2,4)
STRIPS=((eq.MIN_Z,-3.-(18.+eq.MIN_Z)),(-3.+(18.+eq.MIN_Z),19.))
# Uniform midpoint quadrature in each strip. Grouping changes the pressure
# degrees of freedom only. It leaves the integration points fixed.
COUNT={"short":128,"long":608}


def size(key,level):
    if level not in LEVELS:
        raise ValueError("Unsupported patch density")
    return (2 if key=="short" else 4)*level,3*level


def quadrature(key):
    nx=COUNT[key]
    end=eq.LENGTHS[key]
    width=(end-126.)/nx
    ix=np.arange(nx)
    for b,(lo,hi) in enumerate(STRIPS):
        nz=160*(b+1)
        height=(hi-lo)/nz
        iz=np.arange(nz)
        u,v=np.meshgrid(ix,iz,indexing="ij")
        x,z=126.+width*(u+.5),lo+height*(v+.5)
        mask=np.ones(x.shape,dtype=bool)
        for a,c in product(eq.LOCS[key],(-11.,11.)):
            mask&=(x-a)**2+(z-c)**2>=1.65**2
        num,k=size(key,max(LEVELS))
        i,j=u[mask]//(nx//num),v[mask]//40+4*b
        yield np.stack([x[mask],z[mask]],axis=1),i*k+j,width*height


class Surface:
    """Barycentric interpolation restricted to triangles on the bearing plane."""
    def __init__(self,key,x,tri):
        i=np.max(abs(x[tri,1]-5.),axis=1)<1.e-6
        faces=tri[i]
        mean=x[faces,0].mean(axis=1)
        self.tri=faces[(mean>121.4)&(mean<eq.LENGTHS[key])]
        p=x[self.tri][:,:,[0,2]]
        self.tree=cKDTree(p.mean(axis=1))
        self.first=p[:,0]
        self.inverse=np.linalg.inv(p[:,1:]-p[:,:1])

    def interpolate(self,points):
        _,ids=self.tree.query(points,k=min(12,len(self.first)))
        d=points[:,None,:]-self.first[ids]
        t=np.einsum("ijk,ijkl->ijl",d,self.inverse[ids])
        weights=np.concatenate((1.-t.sum(axis=2,keepdims=True),t),axis=2)
        # On an edge either incident triangle gives the same nodal vector.
        score=np.min(weights,axis=2)
        best=np.argmax(score,axis=1)
        rows=np.arange(len(points))
        w=weights[rows,best]
        faces=ids[rows,best]
        for i in np.flatnonzero(w.min(axis=1)<-1.e-8):
            t=np.einsum("ij,ijk->ik",points[i]-self.first,self.inverse)
            full=np.column_stack((1.-t.sum(axis=1),t))
            faces[i]=full.min(axis=1).argmax()
            w[i]=full[faces[i]]
        if min(w.ravel())<-1.e-8:
            raise ValueError(f"Unmapped surface quadrature at {points[w.min(axis=1).argmin()]}")
        w=np.maximum(w,0.)
        return self.tri[faces],w/w.sum(axis=1,keepdims=True)


def basis(key,x,tri):
    surface=Surface(key,x,tri)
    shape=(int(np.prod(size(key,4))),len(x))
    active=csr_matrix(shape)
    count=0
    for points,cell,area in quadrature(key):
        for first in range(0,len(points),12000):
            sl=slice(first,first+12000)
            face,weights=surface.interpolate(points[sl])
            xyz=x[face]
            test=np.einsum("ij,ijk->ik",weights,xyz)
            np.testing.assert_allclose(test[:,[0,2]],points[sl],rtol=0.,atol=1.e-6)
            np.testing.assert_allclose(test[:,1],5.,rtol=0.,atol=1.e-6)
            active+=coo_matrix((area*weights.ravel(),(np.repeat(cell[sl],3),face.ravel())),
                               shape=shape).tocsr()
            count+=len(face)
    patch=np.asarray(active.sum(axis=1)).ravel()
    ids=np.flatnonzero(patch>0.)
    area=patch[ids]
    err=area.sum()/seated_check.area(key)-1.
    if abs(err)>=.01:
        raise ValueError("Bearing surface area not resolved")
    b=active[ids].multiply((1./area)[:,None]).tocsr()
    assert min(b.data)>=0.
    return b,area,ids,dict(quadrature=count,coverage_mm2=float(area.sum()),area_error=err,
                           patches=len(area),unused=len(patch)-len(ids))


def barrels(key,x,tri):
    p=x[tri]
    rows=[]
    for a,z in product(eq.LOCS[key],(-11.,11.)):
        r=np.hypot(p[:,:,0]-a,p[:,:,2]-z)
        mask=(np.max(abs(r-1.25),axis=1)<1.e-6)&(np.min(p[:,:,1],axis=1)>5.-1.e-6)
        # The end cap can share the centerline. Keep only actual cylindrical walls.
        mask&=np.ptp(p[:,:,1],axis=1)>1.e-6
        faces=tri[mask]
        q=x[faces]
        areas=.5*np.linalg.norm(np.cross(q[:,1]-q[:,0],q[:,2]-q[:,0]),axis=1)
        depth=9. if a<134. else 6.75
        assert abs(areas.sum()/(depth*2.*np.pi*1.25)-1.)<.10
        loads=np.bincount(faces.ravel(),weights=np.repeat(areas/3.,3),minlength=len(x))
        f=solid.distribution(x,loads,(a,z))
        assert min(f)>=-1.e-12
        rows.append(f)
    return csr_matrix(np.array(rows))


def reactions(key,x,tri):
    positive,area,ids,info=basis(key,x,tri)
    negative=barrels(key,x,tri)
    drive=solid.surface(x,tri,[(0,96.1,103.4)],2,-21.2)
    b=solid.distribution(x,drive,(99.65,-21.2))
    # All channels include the force sign. Last channel is drive per N.
    loads=vstack((positive,-negative,-csr_matrix(b[None,:])),format="csr")
    sign=np.r_[np.ones(len(area)),-np.ones(negative.shape[0]+1)]
    np.testing.assert_allclose(np.asarray(loads.sum(axis=1)).ravel(),sign,atol=1.e-9)
    center=(loads@x)/sign[:,None]
    np.testing.assert_allclose(center[-1,[0,2]],[99.65,-21.2],atol=1.e-7)
    np.testing.assert_allclose(center[len(area):-1][:,[0,2]],
                               list(product(eq.LOCS[key],(-11.,11.))),atol=1.e-7)
    return loads,dict(areas=area,ids=ids,center=center,sign=sign),info


def group(key,fields,level):
    """Fine patch resultants generated by a uniform pressure in each coarse cell."""
    n,k=size(key,4)
    nx,nz=size(key,level)
    i,j=np.divmod(fields["ids"],k)
    label=i//(n//nx)*nz+j//(k//nz)
    ids,mapping=np.unique(label,return_inverse=True)
    a=fields["areas"]
    expressed=np.bincount(mapping,weights=a)
    axis=len(fields["center"])-len(a)
    p=np.zeros((len(a)+axis,len(ids)+axis))
    p[np.arange(len(a)),mapping]=a/expressed[mapping]
    p[-axis:,-axis:]=np.eye(axis)
    np.testing.assert_allclose(p.sum(axis=0),1.,atol=1.e-8)
    # The last coordinate is the drive. It is a prescribed load.
    return dict(areas=expressed,ids=ids,center=p.T@fields["center"],
                sign=p.T@fields["sign"],G=p.T@fields["G"]@p,T=p)
