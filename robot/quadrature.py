"""Quadrature over edges and interiors of the existing mesh. No extra inertial nodes."""
import numpy as np


def samples(sheet,order):
    """Lumped nodes of a regular triangular subdivision, shared across incident faces."""
    if order==1:
        n=len(sheet.vertices)
        return (np.repeat(np.arange(n)[:,None],3,axis=1),
                np.tile([1.,0.,0.],(n,1)),sheet.mass_fraction*sheet.area)
    if order not in (2,3,4,5,6,8,12):
        raise ValueError("Unsupported surface coverage")
    x=sheet.vertices[sheet.triangles]
    unit=np.linalg.norm(np.cross(x[:,1]-x[:,0],x[:,2]-x[:,0]),axis=1)/(6*order*order)
    labels={}
    for i in range(order+1):
        for j in range(order+1-i):
            w=np.array([i,j,order-i-j])
            active=w>0
            count=[0,1,3,6][active.sum()]
            for face,area in zip(sheet.triangles[:,active],unit):
                key=tuple(sorted(zip(face,w[active])))
                labels[key]=labels.get(key,0.)+count*area
    ids=[]
    weights=[]
    for k in labels:
        a,b=zip(*k)
        ids.append(a+(a[0],)*(3-len(a)))
        weights.append(b+(0,)*(3-len(b)))
    values=np.array(list(labels.values()))
    np.testing.assert_allclose(values.sum(),sheet.area,atol=1e-10)
    return np.array(ids),np.array(weights)/order,values

def partition(n):
    """Equal-area, counterclockwise subtriangles in barycentric coordinates."""
    if n not in (1,2,3,4,6):
        raise ValueError("Unsupported subdivision")
    def p(i,j):
        return (i,j,n-i-j)
    faces=[]
    for i in range(n):
        for j in range(n-i):
            b,c=p(i+1,j),p(i,j+1)
            faces.append((p(i,j),b,c))
            if i+j+1<n:
                faces.append((b,p(i+1,j+1),c))
    assert len(faces)==n**2
    return np.asarray(faces,dtype=float)/n


def surface(sheet,order,rule="nodes"):
    """Integrate on material sites without increasing inertial degrees of freedom."""
    if rule=="nodes":
        return samples(sheet,order)
    faces=sheet.triangles
    x=sheet.vertices[faces]
    area=.5*np.linalg.norm(np.cross(x[:,1]-x[:,0],x[:,2]-x[:,0]),axis=1)
    pieces=partition(order)
    if rule=="centers":
        centers=pieces.mean(axis=1)
        weights=np.tile(centers,(len(faces),1))
    elif rule=="orbit":
        # An incircle orbit produces the barycentric second moments of
        # a uniform triangle at every phase. Cyclic permutations give
        # three equally weighted sites. Faces are deterministic in the mesh.
        phase=np.arange(len(faces)*len(pieces),dtype=float).reshape(len(faces),-1)
        phase=(phase+.5)*((np.sqrt(5.)-1.)*.5)
        theta=(phase-np.floor(phase))*2.*np.pi/3.
        coords=(1.+np.cos(theta[:,:,None]+2.*np.pi*np.arange(3)/3.))/3.
        orbit=np.stack((coords,np.roll(coords,1,2),np.roll(coords,2,2)),axis=2)
        weights=np.einsum("fntk,nkj->fntj",orbit,pieces).reshape(-1,3)
    else:
        raise ValueError("Unknown pressure rule")
    count=len(weights)//len(faces)
    ids=np.repeat(faces,count,axis=0)
    values=np.repeat(area/count,count)
    if weights.min()<0. or not np.isclose(values.sum(),sheet.area,rtol=1.e-12):
        raise ArithmeticError("Invalid pressure stencil")
    return ids,weights,values
