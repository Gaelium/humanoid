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


ROUND=("cup","mug","bowl","plate","palmbrush","rack","sink","shelf")
LONG=("spoon","scrubber","block","bin","handoff")


def stem(p):
    xy=p[:,:2]
    covariance=np.cov(xy.T)
    _,vec=np.linalg.eigh(covariance)
    x,y=vec[:,1]
    angle=(atan2(y,x)+pi/2)%pi-pi/2
    # The wide end is the bowl. Estimate the shaft axis on the narrow middle.
    for _ in range(2):
        local=xy@rot(angle)
        lo,hi=np.percentile(local[:,0],[.35,99.65])
        region=(local[:,0]>lo+.06*(hi-lo))&(local[:,0]<lo+.55*(hi-lo))
        if region.sum()<15:
            raise Unseen("stem")
        q=local[region]
        dy=np.polyfit(q[:,0]-q[:,0].mean(),q[:,1],1)[0]
        angle+=atan2(dy,1.)
    local=xy@rot(angle)
    lo,hi=np.percentile(local[:,0],[.35,99.65])
    a=(hi-lo)/.925
    q=local[local[:,0]<lo+.55*(hi-lo),1]
    left,right=np.percentile(q,[1,99])
    width=(right-left)/.6
    center=np.array([lo+.4*a,.5*(left+right)])@rot(angle).T
    return center,(a,width,.005),angle


def circular(k,p,table):
    high=np.percentile(p[:,2],99.2)
    rim=p[p[:,2]>high-.0045]
    h=high-table-.0008
    if k=="shelf":
        rim=p[(p[:,2]<high-.005)&(p[:,2]>table+.013)]
    elif k=="palmbrush":
        rim=p[(p[:,2]>high-.027)&(p[:,2]<high-.006)]
    xy,r,loss=fit_circle(rim)
    if loss>.005:
        raise Unseen("rim_residual")
    theta=0.
    if k in ("plate","bowl"):
        # Outer radius and wall centerline height for a flared, 8 mm thick rim.
        slope=atan2(r*(.16 if k=="plate" else .36),max(.006,h-.004))
        r+=.004+.0015*sin(slope)
        h-=.004*sin(slope)
    if k in ("cup","sink","rack","mug"):
        r+=.002
    if k=="mug":
        xy0=p[:,:2]-xy
        handle=xy0[np.linalg.norm(xy0,axis=1)>r+.017]
        if len(handle)>=12:
            x,y=handle.mean(axis=0)
            theta=(atan2(y,x)+pi/2)%pi-pi/2
    if k=="palmbrush":
        r+=.001
    return xy,(2*r,2*r,h),theta


def article(s):
    k=s.task
    nominal=np.array(layout.DIMS[k][:3])
    candidates=[]
    for p in pieces(s):
        footprint=np.ptp(p[:,:2],axis=0)
        if (footprint.max()>max(.315,1.55*nominal.max()) or
            len(p)<24 or footprint.min()<.008 or np.ptp(p[:,2])<.001):
            continue
        high=np.percentile(p[:,2],99.2)
        try:
            if k=="spoon":
                center,dims,theta=stem(p)
            elif k in ROUND:
                if footprint.max()>1.72*nominal[0] and k!="mug":
                    continue
                center,dims,theta=circular(k,p,s.table)
            else:
                center,size,theta=rectangle(p[p[:,2]>high-.005])
                dims=(*size,high-s.table-.0012)
        except Unseen:
            continue
        ratio=np.array(dims)/nominal
        # Limit impossible object sizes. A size prior is weaker on a partially hidden jar.
        low=[.75,.58,.54 if k=="shelf" else .68]
        if np.any(ratio<low) or np.any(ratio>[1.49,1.46,1.16]):
            continue
        x,y=center
        if not (.47<x<1.43 and -.31<y<.34 and abs(theta)<.77):
            continue
        # A familiar shape plus a broad instruction to work on the near half of the surface.
        lateral=0. if k=="bin" else .1
        rank=abs(y-lateral)+.42*(x-s.front)+.27*np.sum(np.abs(np.log(ratio)))
        if k in ("cup","mug","palmbrush","rack","sink","shelf"):
            # Avoid a distractor whose aspect does not fit the requested shape.
            rank+=abs(np.log(ratio[0]*ratio[2]))*.35
        candidates.append((rank,center,dims,theta,len(p)))
    if not candidates:
        raise Unseen("no_object")
    candidates.sort(key=lambda x:x[0])
    return candidates[0][1:],len(candidates)


def handle(k,camera,image):
    plane,candidates=bars(camera,image)
    i=1 if k=="drawer" else 2
    for p in candidates:
        extents=np.ptp(p,axis=0)
        if len(p)<40 or not (.083<extents[i]<.23 and .015<extents[3-i]<.048):
            continue
        lo,hi=np.percentile(p[:,i],[.5,99.5])
        mid=.5*(lo+hi)
        q=p[abs(p[:,i]-mid)<.04]
        try:
            center,r,loss=fit_circle(q[:,[0,3-i,i]])
        except Unseen:
            continue
        if not .008<r<.019 or loss>.0025:
            continue
        length=hi-lo-2*r
        y,z=(mid,center[1]) if i==1 else (center[1],mid)
        dims=(2*r,length,2*r) if i==1 else (2*r,2*r,length)
        return center[0],y,z,dims,plane,len(q)
    raise Unseen("no_bar")


def obstacles(s,xy):
    # Fit other standing objects on the worktop, including the raised draining board.
    x,y,z=s.cloud.T
    floor=s.table+s.lip
    good=(z>floor+.035)&(z<floor+.163)&(x>s.front+.025)&(x<s.back-.021)&(abs(y)<.39)
    if s.lip:
        good&=y<xy[1]-.18
    out=[]
    for p in clusters(s.cloud[good]):
        lo,hi=np.percentile(p,[.5,99.5],axis=0)
        if (.106<hi[2]-floor<.142 and np.all((.037<hi[:2]-lo[:2])&(hi[:2]-lo[:2]<.082))):
            delta=.5*(lo[:2]+hi[:2])-xy
            if np.linalg.norm(delta)>.072:
                out.append([*delta,s.lip])
    return out


def estimate(k,camera,image):
    """No simulator callbacks, per-scene metadata, generator seeds or instance labels."""
    d=layout.nominal(k)
    d.update(room_id="depth",item_id="category",mu=.50,material="assumed",neighbors=[],
             shape="standard",skirt=0,layout="observed")
    if k in layout.FURNITURE:
        x,y,z,dims,plane,n=handle(k,camera,image)
        front=x-.225
        back=x+.46
        theta=0.
        report=dict(pixels=n,facade_m=plane,candidates=1)
    else:
        s=worktop(k,camera,image)
        (xy,dims,theta,n),alternatives=article(s)
        x,y=xy
        z=s.table
        front=s.front
        back=s.back
        d["neighbors"]=obstacles(s,xy)
        d["clutter"]=len(d["neighbors"])
        if s.lip:
            d["lip"]=s.lip
        if k=="shelf":
            near=s.cloud
            planes=peaks(near[(near[:,2]>z+.155)&(near[:,2]<z+.42),2])
            if planes:
                d["headroom"]=max(dims[2]+.001,planes[0][1]-z-.032)
        report=dict(pixels=n,plane_pixels=s.deck_count,candidates=alternatives)
    if not .43<z<1.33 or not .35<front<x-.095 or back<=x+.06:
        raise Unseen("layout")
    # Pick a stop in the measured chassis frame. No approach distance is supplied.
    drive=float(np.clip(front-.333,.07,.53))
    d.update(x=x-drive,y=y,z=z,yaw=theta,drive=drive,front=front-drive,wall=back-drive,
             dims=[*dims,d["dims"][3]])
    return d,report
