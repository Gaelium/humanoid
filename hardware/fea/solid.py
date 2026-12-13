"""Small-strain isotropic P1 tetrahedra. Coordinates in mm, force in N."""
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu


def geometry(x,tet):
    p=x[tet]
    a=p[:,1:]-p[:,0:1]
    v=np.linalg.det(a)/6.
    if np.any(v<=1.e-11):
        raise ValueError("Degenerate or reversed volume")
    g=np.linalg.inv(a).transpose(0,2,1)
    return v,np.concatenate((-g.sum(axis=1,keepdims=True),g),axis=1)


def tensor(E,nu):
    if not E>0. or not -1.<nu<.5:
        raise ValueError("Invalid elastic constants")
    lam=E*nu/((1.+nu)*(1.-2.*nu))
    mu=.5*E/(1.+nu)
    d=np.diag([2*mu]*3+[mu]*3)
    d[:3,:3]+=lam
    return d


def strain(g):
    b=np.zeros((len(g),6,12))
    for i in range(3):
        b[:,i,i::3]=g[:,:,i]
    for i,(j,k) in enumerate(((0,1),(1,2),(2,0))):
        b[:,i+3,k::3]=g[:,:,j]
        b[:,i+3,j::3]=g[:,:,k]
    return b


def build(x,tet,E,nu):
    v,g=geometry(x,tet)
    d=tensor(E,nu)
    system=None
    size=(3*len(x),)*2
    for first in range(0,len(v),30000):
        part=slice(first,first+30000)
        b=strain(g[part])
        k=(b.transpose(0,2,1)@d@b)*v[part,None,None]
        dof=(tet[part,:,None]*3+np.arange(3)).reshape(-1,12)
        chunk=coo_matrix((k.ravel(),(np.repeat(dof,12,axis=1).ravel(),
                         np.tile(dof,(1,12)).ravel())),shape=size).tocsc()
        system=chunk if system is None else system+chunk
    return system,v,g,d


def field(g,d,tet,u):
    # Use the displacement gradient directly for an independent work check.
    h=u[tet].transpose(0,2,1)@g
    eps=np.stack([h[:,0,0],h[:,1,1],h[:,2,2],h[:,0,1]+h[:,1,0],
                  h[:,1,2]+h[:,2,1],h[:,2,0]+h[:,0,2]],axis=1)
    stress=eps@d
    e=.5*np.sum(stress*eps,axis=1)
    a,b,c,p,q,r=stress.T
    vm=np.sqrt(.5*((a-b)**2+(b-c)**2+(a-c)**2)+3*(p*p+q*q+r*r))
    return eps,stress,e,vm


def solve(K,f,anchor):
    """All three translations fixed at each chosen bearing land node."""
    free=np.repeat(~anchor,3)
    dims=f.shape
    if not anchor.any() or not free.any() or dims[1:]!=(len(anchor),3):
        raise ValueError("Check clamp and right sides")
    a=K[free,:][:,free].tocsc()
    load=f.reshape(len(f),-1)
    u=np.zeros_like(load,dtype=float)
    lu=splu(a,permc_spec="MMD_AT_PLUS_A",diag_pivot_thresh=0.,options={"SymmetricMode":True})
    u[:,free]=lu.solve(load[:,free].T).T
    reactions=(K@u.T).T-load
    if np.max(np.abs(reactions[:,free]))>=1.e-6:
        raise ArithmeticError("Residual forces on free nodes")
    reactions[:,free]=0.
    return u.reshape(dims),reactions.reshape(dims)


def surface(x,tri,axes,plane,value):
    """Positive tributary area for each node in a planar contact patch."""
    q=x[tri]
    faces=tri[np.max(abs(q[:,:,plane]-value),axis=1)<1.e-6]
    center=x[faces].mean(axis=1)
    for dimension,lo,hi in axes:
        keep=(center[:,dimension]>=lo)&(center[:,dimension]<=hi)
        faces=faces[keep]
        center=center[keep]
    p=x[faces]
    area=.5*np.linalg.norm(np.cross(p[:,1]-p[:,0],p[:,2]-p[:,0]),axis=1)
    if not len(area) or min(area)<=0.:
        raise ValueError("Empty or degenerate surface")
    return np.bincount(faces.ravel(),weights=np.repeat(area/3.,3),minlength=len(x))


def distribution(x,area,target):
    """Fit force and the two independent moments for a unit transverse traction."""
    lever=np.column_stack((np.ones(len(x)),x[:,0]-target[0],x[:,2]-target[1]))
    # Use target Z from the planar drive land. Its associated moment
    # condition is redundant if all loaded points have that same Z.
    dof=[0,1] if np.max(abs(lever[area>0,2]))<1.e-7 else [0,1,2]
    b=lever[:,dof]
    w=area*(b@np.linalg.solve((b.T*area)@b,np.eye(len(dof))[0]))
    np.testing.assert_allclose(w@lever,[1.,0.,0.],atol=1.e-8)
    return w


def patch():
    """Manufactured cubic body with an unconstrained interior node."""
    x=np.array([(a,b,c) for a in (0.,1.) for b in (0.,1.) for c in (0.,1.)]+[(.5,.5,.5)])
    tri=[]
    for i in range(3):
        for j in (0,1):
            a,b,c,d=np.flatnonzero(x[:,i]==j)
            tri.extend([[a,b,d],[a,d,c]])
    tet=np.column_stack((tri,[8]*12))
    signs=np.linalg.det(x[tet[:,1:]]-x[tet[:,:1]])
    tet[signs<0]=tet[signs<0][:,[1,0,2,3]]
    k,v,g,d=build(x,tet,2000.,.35)
    assert abs(v.sum()-1.)<1.e-10
    for w in np.eye(3):
        for u in (np.tile(w,(9,1)),np.cross(x,w)):
            assert np.linalg.norm(k@u.ravel())<1.e-9
    jac=np.array([[.001,.002,-.004],[.003,-.008,.007],[-.002,-.004,.004]])
    disp=x@jac.T+[1.,-.2,.05]
    y=splu(k[-3:,-3:].tocsc()).solve(-(k[-3:,:-3]@disp[:-1].ravel()))
    np.testing.assert_allclose(y,disp[-1],atol=1.e-12)
    eps,sig,energy,vm=field(g,d,tet,disp)
    ref=np.array([.001,-.008,.004,.005,.003,-.006])
    np.testing.assert_allclose(eps,np.tile(ref,(12,1)),atol=1.e-12)
    np.testing.assert_allclose(energy,.5*(ref@d@ref),atol=1.e-12)
    assert np.ptp(vm)<1.e-9
    # Uniform traction and the full Poisson contraction field under
    # pure uniaxial loading give the same consistent nodal forces.
    pull=surface(x,np.array(tri),[],0,1.)-surface(x,np.array(tri),[],0,0.)
    force=np.column_stack((2.*pull,np.zeros((len(x),2))))
    exact=x*[.001,-.00035,-.00035]
    np.testing.assert_allclose(k@exact.ravel(),force.ravel(),atol=1.e-10)
    return float(np.linalg.norm(k@exact.ravel()-force.ravel()))


if __name__=="__main__":
    print("Uniaxial force residual N",patch())
