"""Transport an unsupported crease from the center of a flat single article."""
import numpy as np

from . import fold_path,fold_score
from .fingers import blend


def reference(c,t):
    """The same jaw commands and initial lift as the edge half fold."""
    if (c["crease"] not in ("line","arc") or c["size"]!=[.24,.32]
            or c["travel"]!=6. or c["layers"]!=1 or c["task"]!="half"
            or c["inset"]!=.12 or c["exit_offset"]!=-.12
            or c["height"]!=.068 or c["release_height"]!=.068
            or any(c[k]!=0. for k in ("splay","feed","release_shift"))):
        raise ValueError("Unregistered center crease")
    t=np.asarray(t,dtype=float)
    q=fold_path.request(c,t)
    down=blend(t,6.8,9.8)
    if c["crease"]=="arc":
        theta=.5*np.pi*down
        slide=np.sin(theta)
        down=1.-np.cos(theta)
    else:
        slide=down
    q[...,0]+=(.108*slide)[...,None]
    height=.072*blend(t,3.8,5.4)-.032*blend(t,5.8,6.8)-.094*down
    q[...,2]+=height[...,None]
    return q


def path(c,dt):
    t=np.arange(round(fold_path.times(c)["duration"]/dt)+1)*dt
    return reference(c,t)


def check(c):
    return fold_path.check_path(c,path(c,.005),.005)


def plan(c):
    dt=c["dt"]
    q=path(c,dt)
    return q,fold_path.velocity(q,dt)


def inverted(x,rest,mesh):
    """Check registration and layer order using material points, with no pose fit."""
    nx,ny=mesh
    if nx%2!=1:
        raise ValueError("Expected an observable midline")
    h=nx//2
    grid=x.reshape(nx,ny,3)
    near,far=grid[:h],grid[-h:][::-1]
    desired=rest.reshape(nx,ny,3)[-h:][::-1,:,:2].copy()
    desired[:,:,0]=.120-desired[:,:,0]
    error=1000.*np.linalg.norm(far[:,:,:2]-desired,axis=2)
    return dict(reflected_mm=np.median(error),reflected_p90_mm=np.percentile(error,90),
                above_clear=np.mean(near[:,:,2]-far[:,:,2]>=.0015),
                crease_x_mm=1000*np.median(grid[h,:,0]),height_mm=1000*np.ptp(x[:,2]))


def alternative(m,events):
    """An extra orientation-specific readout. Never mutate the original outcome."""
    flags=[k for k in events if k!="anchor"]
    for name,reject in (("paired",m["fold_mm"]>15.),("pair_tail",m["p90_mm"]>30.),
                        ("hems",m["hem_mm"]>30.),("order_gap",m["above_clear"]<.85),
                        ("flat",m["height_mm"]>20.),("reflection",m["reflected_mm"]>15.),
                        ("clearance",m["pause_min_mm"]<5.)):
        if reject:
            flags.append(name)
    return flags


class Crease(fold_score.Score):
    def __init__(self,c,sheet,x):
        super().__init__(c,sheet,x)
        self.profile=[]
        self.pause=[]
        self.first=[None,None]
        self.free=[False,False]

    def observe(self,t,x,p,s):
        self.sample(t,x,p)
        # End-of-step snapshots every 10 ms, including the complete crest pause.
        edges=np.array([x[:self.ny],x[-self.ny:]])
        low=1000.*(edges[:,:,2].min(axis=1)-self.c["radius"])
        if 5.4-1.e-7<=t<=5.8+1.e-7:
            self.pause.append(low.min())
        if t>=3.8-1.e-7:
            for j,v in enumerate(low):
                if v>=5.:
                    self.free[j]=True
                elif self.free[j] and v<=.05 and self.first[j] is None:
                    self.first[j]=t
        if round(t*100)%10==0:
            v=1000.*(edges[1]-edges[0])
            self.profile.append([t,*low,1000.*np.median(edges[0,:,0]),1000.*np.median(edges[1,:,0]),
                                 np.percentile(np.linalg.norm(v[:,:2],axis=1),90),
                                 np.percentile(np.linalg.norm(v,axis=1),90)])

    def finish(self,x,m,tests):
        super().finish(x,m,tests)
        if len(self.pause)!=41:
            raise ValueError("Incomplete high pause")
        m.update(**inverted(x,self.x0,self.c["mesh"]),pause_min_mm=min(self.pause),
                 return_s=self.first,hem_profile=self.profile)


def solve(c,row,capture=None):
    from .fold_free import execute
    from .fingers import fabric
    if not c["self_collision"] or not c["inspect_faces"]:
        raise ValueError("Need cloth and finger collision")
    sheet,x,n=fabric(c)
    execute(c,row,capture,sheet,x,n,Crease(c,sheet,x),check(c),fold_path.times(c)["duration"],plan)
    m=row["metrics"]
    if "hem_profile" in m:
        m["inverted_flags"]=alternative(m,row["events"])
