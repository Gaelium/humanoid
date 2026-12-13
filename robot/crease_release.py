"""F42a. Place the ridge lower or further forward and let one finger open away."""
import numpy as np

from . import crease,fold_path,fold_score
from .fingers import blend,fabric


def reference(c,t):
    end,low,follow=c["laydown"]
    if (end not in (108,120) or low not in (4,14) or follow not in (0,1) or
            c["crease"]!="line" or c["opening"]!=.036 or c.get("minimum",.0008)!=.0008
            or c["release_gap"]!=.048 or c["radius"]!=.0015):
        raise ValueError("Unexpected crease test")
    q=crease.reference(c,t)
    u=np.asarray(t,dtype=float)
    place=blend(u,6.8,9.8)
    start=fold_path.times(c)["release"]
    release=blend(u,start,start+1.22)
    forward=.5*(c["release_gap"]-c.get("minimum",.0008))
    q[...,0]+=((end-108)*.001*place+follow*forward*release)[...,None]
    q[...,2]+=((low-14)*.001*place)[...,None]
    return q


def path(c,dt):
    t=np.arange(round(fold_path.times(c)["duration"]/dt)+1)*dt
    return reference(c,t)


def check(c):
    return fold_path.check_path(c,path(c,.005),.005)


def plan(c):
    q=path(c,c["dt"])
    return q,fold_path.velocity(q,c["dt"])


def instants(c):
    clock=fold_path.times(c)
    t=lambda k:round(clock[k]*100)
    return tuple(sorted(set(range(880,t("duration")+1,5)).union(
        (t("down"),t("release"),t("release")+122,t("retreat"),t("duration")))))


class Opening(crease.Crease):
    def __init__(self,c,sheet,x):
        super().__init__(c,sheet,x)
        self.samples=[]
        self.marks=instants(c)
        self.goal=reference(c,np.array(self.marks)*.01)
        self.dx=2.*self.tips[0].support[0]
        self.dz=self.tips[0].support[2]

    def observe(self,t,x,p,s):
        super().observe(t,x,p,s)
        i=len(self.samples)
        step=round(t*100)
        if i>=len(self.marks) or step!=self.marks[i]:
            return
        out=crease.inverted(x,self.x0,self.c["mesh"])
        original=fold_score.placement(x,self.x0,self.c["mesh"])
        out.update({k:original[k] for k in ("fold_mm","p90_mm","hem_mm","stationary_mm","above","across")})
        out.update(centers_mm=1000*p[:,:3],gap_mm=1000*(p[1::2,0]-p[::2,0]-self.dx),
                   underside_mm=1000*(p[:,2]-self.dz),
                   requested_mm=1000*self.goal[i,::2,0],t=t)
        self.samples.append(out)

    def finish(self,x,m,tests):
        super().finish(x,m,tests)
        if len(self.samples)!=len(self.marks):
            raise ArithmeticError("Missing release trace")
        m["opening_trace"]=self.samples


def solve(c,row,capture=None):
    from .fold_free import execute
    if not c["self_collision"] or not c["inspect_faces"]:
        raise ValueError("Collision checks must remain active")
    sheet,x,n=fabric(c)
    execute(c,row,capture,sheet,x,n,Opening(c,sheet,x),check(c),fold_path.times(c)["duration"],plan)
    m=row["metrics"]
    if "hem_profile" in m:
        m["inverted_flags"]=crease.alternative(m,row["events"])
