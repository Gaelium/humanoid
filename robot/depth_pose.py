"""Single-view pose fitting. Only task, intrinsic/extrinsic calibration and depth enter here."""
from dataclasses import dataclass
from math import atan2,cos,hypot,pi,sin

import numpy as np
from scipy import ndimage
from scipy.optimize import least_squares
from scipy.spatial import ConvexHull,QhullError

from . import home_layout as layout


class Unseen(ValueError):
    """No sufficiently supported estimate."""


def peaks(data,minimum=180):
    """Modes of an axial histogram with a 7 mm box filter."""
    if len(data)<minimum:
        return []
    counts=np.bincount(np.rint(data*1000).astype(int))
    vote=np.convolve(counts,np.ones(7),mode="same")
    result=[]
    for _ in range(10):
        i=vote.argmax()
        if vote[i]<minimum:
            break
        near=data[np.abs(data-i*.001)<.004]
        if len(near):
            result.append((int(vote[i]),float(np.median(near))))
        vote[max(0,i-19):i+20]=0
    return result


def clusters(points,scale=.003):
    """Planar components. Collapse a short gap from missed rays but keep only the observed points."""
    if len(points)<12:
        return []
    xy=points[:,:2]
    cell=np.floor((xy-xy.min(axis=0))/scale).astype(int)+2
    image=np.zeros(cell.max(axis=0)+3,bool)
    x,y=cell.T
    image[x,y]=True
    structure=np.ones((3,3),bool)
    regions,n=ndimage.label(ndimage.binary_dilation(image,structure),structure)
    code=regions[x,y]
    return [points[code==i] for i in np.argsort(-np.bincount(code,minlength=n+1))[:25]
            if i and (code==i).sum()>=12]


def rot(theta):
    return np.array([[cos(theta),-sin(theta)],[sin(theta),cos(theta)]])


def rectangle(points):
    if len(points)<10:
        raise Unseen("outline")
    try:
        xy=points[:,:2]
        boundary=xy[ConvexHull(xy).vertices]
    except QhullError as exc:
        raise Unseen("collinear") from exc
    edges=np.diff(np.vstack((boundary,boundary[:1])),axis=0)
    candidates=np.arctan2(edges[:,1],edges[:,0])
    candidates=(candidates+pi/4)%(pi/2)-pi/4
    corners=np.stack([boundary@rot(x) for x in candidates])
    area=np.prod(np.ptp(corners,axis=1),axis=1)
    theta=float(candidates[area.argmin()])
    lo,hi=np.percentile(xy@rot(theta),[.35,99.65],axis=0)
    center=(.5*(lo+hi))@rot(theta).T
    return center,hi-lo,theta


def fit_circle(points):
    if len(points)<10:
        raise Unseen("rim")
    a=points[:,:2]
    def delta(p):
        return np.linalg.norm(a-p[:2],axis=1)-p[2]
    xy=np.mean(a,axis=0)
    x=a-xy
    z,_,rank,_=np.linalg.lstsq(np.c_[2*x,np.ones(len(a))],(x*x).sum(axis=1),rcond=None)
    if rank<3:
        raise Unseen("arc")
    r=np.sqrt(max(0.,z[2]+z[0]**2+z[1]**2))
    fit=least_squares(delta,[*(z[:2]+xy),r],loss="soft_l1",f_scale=.0015,max_nfev=25)
    if not fit.success or not .007<fit.x[2]<.18:
        raise Unseen("radius")
    return fit.x[:2],fit.x[2],float(np.median(abs(fit.fun)))


@dataclass
class Scene:
    task:str
    cloud:np.ndarray
    table:float
    front:float
    back:float
    lip:float
    deck_count:int


def worktop(task,camera,image):
    xyz=camera.cloud(image)
    x,y,z=xyz.T
    cloud=xyz[(x>.373)&(x<1.83)&(abs(y)<.68)&(z>.365)&(z<1.623)]
    if len(cloud)<1200:
        raise Unseen("no_range")
    x,y,z=cloud.T
    focus=(abs(y)<.425)&(x<1.5)
    levels=peaks(z[focus&(z<1.335)],300)
    if not levels:
        raise Unseen("no_plane")
    count,table=levels[0]
    lip=0.
    if task in ("sink","rack"):
        levels=peaks(z[focus&(y>.055)&(z<1.25)])
        if not levels:
            raise Unseen("no_base")
        count,table=levels[0]
        step=peaks(z[focus&(y<-.09)&(z>table+.060)&(z<table+.23)])
        if not step:
            raise Unseen("no_step")
        lip=step[0][1]-table
    upper=(abs(z-table)<.004)
    if lip:
        upper|=(abs(z-table-lip)<.004)
    face=x[upper&focus]
    if not len(face):
        raise Unseen("no_front")
    front=float(np.percentile(face,.6))
    backs=peaks(x[(x>front+.25)&(z>table-.12)&(abs(y)<.48)],700)
    back=max(float(np.percentile(face,99.5)),backs[0][1] if backs else front+.50)
    return Scene(task,cloud,table,front,back,lip,count)


def pieces(s):
    k=s.task
    x,y,z=s.cloud.T
    lo=.00285 if k=="spoon" else .0085
    hi=max(.157,layout.DIMS[k][2]*1.18)
    good=(z>s.table+lo)&(z<s.table+hi)&(y>-.365)&(y<.39)&(x>s.front+.014)&(x<s.back-.020)
    if k in ("rack","sink"):
        good&=(y>.015)
    if k=="spoon":
        good&=(z<s.table+.012)
    return clusters(s.cloud[good],scale=.0027 if k=="spoon" else .0032)


def bars(camera,image):
    xyz=camera.cloud(image)
    x,y,z=xyz.T
    cloud=xyz[(x>.40)&(x<1.55)&(abs(y)<.46)&(z>.37)&(z<1.47)]
    x,y,z=cloud.T
    planes=peaks(x,1800)
    if not planes:
        raise Unseen("no_facade")
    plane=min(p for n,p in planes)
    keep=(x>plane-.105)&(x<plane-.040)&(y>-.16)&(y<.363)&(z>.47)&(z<1.21)
    return plane,clusters(cloud[keep])
