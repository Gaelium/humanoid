"""Quadrature over edges and interiors of the existing mesh. No extra inertial nodes."""
import numpy as np


def samples(sheet,order):
    """Lumped nodes of a regular triangular subdivision, shared across incident faces."""
    if order==1:
        n=len(sheet.vertices)
        return (np.repeat(np.arange(n)[:,None],3,axis=1),
                np.tile([1.,0.,0.],(n,1)),sheet.mass_fraction*sheet.area)
    if order not in (2,3,4,5,6):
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
