"""Distance between a closed finite cylinder and a closed box.

At each pose a direction gives a separating-axis lower bound. Any two
points in the solids give an upper bound. Minima over the respective
bounds still bracket the minimum over the submitted discrete time series.
"""
import numpy as np

TOL=1.e-5
SLACK=1.e-10


def dot(a,b):
    return np.einsum("ij,ij->i",a,b)


def projection(y,center,axis,r,h):
    """Euclidean projection onto a solid cylinder in the guide frame."""
    delta=y-center
    u=dot(delta,axis)
    radial=delta-u[:,None]*axis
    scale=r/np.maximum(np.linalg.norm(radial,axis=1),r)
    return center+np.clip(u,-h,h)[:,None]*axis+scale[:,None]*radial


def lower(direction,center,axis,half,r,h):
    """Non-unit direction permitted including zero when there is overlap."""
    n=direction/np.maximum(1.e-20,np.linalg.norm(direction,axis=1))[:,None]
    support=(np.abs(n)*half).sum(axis=1)+h*abs(dot(n,axis))+r*np.linalg.norm(np.cross(n,axis),axis=1)
    return np.maximum(0.,dot(n,center)-support-SLACK)


def bounds(center,axis,half,r,h,limit=150,tolerance=TOL):
    """Accelerate alternating projections. Only explicit bounds certify the result."""
    center,axis,half=map(lambda a:np.asarray(a,dtype=float),(center,axis,half))
    if (center.ndim!=2 or center.shape[1]!=3 or not len(center) or axis.shape!=center.shape
            or half.shape!=(3,) or min(r,h,tolerance,*half)<=0. or limit<1
            or not (np.isfinite(center).all() and np.isfinite(axis).all() and np.isfinite([r,h,*half]).all())
            or np.any(np.abs(dot(axis,axis)-1.)>1.e-8)):
        raise ValueError("Invalid discrete poses or support geometry")
    axis=axis/np.linalg.norm(axis,axis=1)[:,None]
    y=np.clip(center,-half,half)
    prior=y.copy()
    lo=np.zeros(len(center))
    best=np.inf
    remaining=np.arange(len(center))
    for k in range(limit):
        c=center[remaining]
        n=axis[remaining]
        p=projection(y,c,n,r,h)
        b=np.clip(p,-half,half)
        diff=p-b
        upper=np.linalg.norm(diff,axis=1)+SLACK
        i=int(np.argmin(upper))
        if upper[i]<best:
            best=upper[i]
            where=int(remaining[i])
            plate=p[i].copy()
            box=b[i].copy()
        lo[remaining]=np.maximum(lo[remaining],lower(diff,c,n,half,r,h))
        # No dropped interval can become competitive as best only decreases.
        keep=lo[remaining]<best-tolerance
        if not np.any(keep):
            break
        y=(b+(k/(k+3.))*(b-prior))[keep]
        prior=b[keep]
        remaining=remaining[keep]
    i=int(np.argmin(lo))
    if lo[i]>best+SLACK:
        raise ArithmeticError("Invalid separation bracket")
    return dict(samples=len(center),rounds=k+1,lower_index=i,upper_index=where,
                lower_mm=1000*lo[i],upper_mm=1000*best,uncertainty_um=(best-lo[i])*1.e6,
                cylinder_mm=plate*1000,box_mm=box*1000,center_mm=center[where]*1000,axis=axis[where],
                half_mm=half*1000,radius_mm=r*1000,height_mm=h*2000)


class Sweep:
    """Read transforms from the collision step without invoking any solver."""
    def __init__(self,m,v,article,length):
        self.article=v.geom(article)
        self.target=v.geom("bguide")
        self.r,self.h,_=m.geom_size[article]
        self.half=m.geom("bguide").size
        self.data=np.empty((length,7))
        self.count=0

    def record(self,t):
        i=self.count
        self.count=i+1
        mat=self.target.xmat.reshape(3,3).T
        self.data[i,0]=t
        self.data[i,1:4]=mat@(self.article.xpos-self.target.xpos)
        self.data[i,4:]=mat@self.article.xmat[2::3]

    def result(self):
        data=self.data[:self.count]
        if not self.count:
            return dict(samples=0)
        out=bounds(data[:,1:4],data[:,4:7],self.half,self.r,self.h)
        out.update(closest_s=data[out["upper_index"],0],lower_s=data[out["lower_index"],0])
        return out


def flags(out,minimum):
    if not out["samples"]:
        return ["no_transfer"]
    bad=[]
    if out["uncertainty_um"]>TOL*1.e6+1.e-8:
        bad.append("gap_precision")
    if out["lower_mm"]<minimum*1.e3:
        bad.append("gap_margin" if out["upper_mm"]<minimum*1.e3 else "gap_uncertain")
    return bad
