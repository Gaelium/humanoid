"""Reference thin-sheet material coordinates, energy and local hinges."""
import numpy as np


def membrane(sheet):
    pos=sheet.vertices[sheet.triangles,:2]
    rest=(pos[:,1:]-pos[:,:1]).transpose((0,2,1))
    determinant=np.linalg.det(rest)
    if np.min(determinant)<1.e-12:
        raise ValueError("Use a non-degenerate right-handed flat pattern with z-independent rest lengths")
    return np.linalg.inv(rest).reshape(-1,4),determinant*.5


def hinges(sheet):
    """Oriented edges. The third node is left of the directed edge in material space."""
    pending={}
    arr=[]
    for i,j,k in sheet.triangles:
        for a,b,c in ((i,j,k),(j,k,i),(k,i,j)):
            if (a,b) in pending:
                raise ValueError("Inconsistent winding")
            if (b,a) in pending:
                arr.append((a,b,c,pending.pop((b,a))))
            else:
                pending[a,b]=c
    rows=np.asarray(arr,dtype=np.int32).reshape(-1,4)
    a,b,c,d=sheet.vertices[rows].transpose((1,0,2))
    ab=b-a
    # Ratio of hinge length to mean opposite height, exact for axial cylindrical curvature.
    denom=np.linalg.norm(np.cross(ab,c-d),axis=1)
    return rows,2*np.sum(ab*ab,axis=1)/denom


def modulus(c):
    e1=c["modulus"]
    e2=c.get("weft",e1)
    nu=c.get("nu",.25)
    shear=c.get("shear",np.sqrt(e1*e2)/(2*(1+nu)))
    if not (-.7<nu<.5 and min(e1,e2,shear)>0):
        raise ValueError("Expected positive membrane energy")
    scale=1/(1-nu*nu)
    return [e1*scale,e2*scale,nu*np.sqrt(e1*e2)*scale,shear]


def energy(sheet,x,c):
    """Independent double precision implementation of the elastic potential, joules."""
    inv,area=membrane(sheet)
    shape=x[sheet.triangles]
    jac=(shape[:,1:]-shape[:,:1]).transpose((0,2,1))@inv.reshape(-1,2,2)
    stretch=np.linalg.norm(jac,axis=1)-1.
    s,t=stretch.T
    shear=(jac[:,:,0]*jac[:,:,1]).sum(axis=1)
    e,f,g,h=modulus(c)
    u=.5*area@(e*s*s+f*t*t+2*g*s*t+h*shear*shear)
    indices,weight=hinges(sheet)
    a,b,c0,d=x[indices].transpose((1,0,2))
    n1,n2=np.cross(b-a,c0-a),np.cross(d-a,b-a)
    theta=np.arctan2(np.linalg.norm(np.cross(n1,n2),axis=1),(n1*n2).sum(axis=1))
    return u,.5*c["bend"]*weight@(theta**2)


def ramp_slide(t,rate,mu):
    """Unilateral sliding with constant Coulomb friction on a rotating gravity vector.

    Integrate g(sin(alpha)-mu cos(alpha)) twice after the first loss of static equilibrium.
    This includes the finite delay to the observed velocity threshold.
    """
    if mu<0 or rate<=0:
        raise ValueError("Expected nonnegative friction and increasing inclination")
    excess=np.maximum(0.,np.asarray(t)*rate-np.arctan(mu))
    return 9.81*np.hypot(1.,mu)*(excess-np.sin(excess))/rate**2
