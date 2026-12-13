"""Dry sponge sensitivity at the same outer dimensions and mass."""
import numpy as np
import mujoco as mj


def parts(d):
    from .home_room import block,GOLD,FOREST,vec
    a,b,h,m=d["dims"]
    t=min(.012,.26*h)
    out=[block("sponge",(0.,0.,.5*(t+h)),(.5*a,.5*b,.5*(h-t)),GOLD,mass=.80*m)]
    stiffness=d["sponge_k"]/9.
    damping=1.2*np.sqrt(stiffness*.20*m/9.)
    for i in range(9):
        pos=[(i//3-1)*a/3.,(i%3-1)*b/3.,0.]
        shoe=block("scour"+str(i),(0.,0.,.5*t),(.164*a,.158*b,.5*t),FOREST,mass=.2*m/9.)
        out.append(f'<body name="foam{i}" pos="{vec(pos)}"><joint name="soft{i}" type="slide" '
                   f'axis="0 0 1" range="-.0005 {.60*t}" stiffness="{stiffness}" '
                   f'damping="{damping}" solreflimit=".002 1"/>'+shoe+'</body>')
    return out


class Band:
    """Read-only work at every rigid step. Preserve the earlier 200 Hz score."""
    def __init__(self,task,dt):
        self.task=task
        self.dt=dt
        self.surface=next(iter(task.support))
        assert len(task.support)==1
        self.body=task.object
        self.f=np.empty(6)
        self.loads=[]
        self.path=[]
        self.held=[]
        self.pads=task.pad["ab".index(task.first_arm)]
        self.handle=task.handle
        self.pressed=[]
        self.m=task.m
        self.v=task.v
        self.q=[self.v.joint("soft"+str(i)).qpos for i in range(9)] if task.plan.c.get("sponge_k") else []

    def observe(self):
        load=0.
        held=set()
        for i,(u,v) in enumerate(self.v.contact.geom):
            if u in self.pads and v in self.handle:
                held.add(u)
            if v in self.pads and u in self.handle:
                held.add(v)
            if ((u==self.surface and v in self.body) or (v==self.surface and u in self.body)):
                mj.mj_contactForce(self.m,self.v,i,self.f)
                load+=max(0.,self.f[0])
        self.held.append(held==self.pads)
        self.loads.append(load)
        self.path.append(float(self.task.item.xpos[0]))
        if self.q:
            self.pressed.append(max(float(p[0]) for p in self.q))

    def audit(self):
        y=np.asarray(self.loads)
        on=(2.<=y)&(y<=18.)&np.asarray(self.held)
        free=y<.05
        pressed=y>30.
        def longest(mask):
            change=np.diff(np.r_[0,mask,0].astype(int))
            return (np.flatnonzero(change==-1)-np.flatnonzero(change==1)).max(initial=0)
        travel=np.abs(np.diff(self.path))*1000.
        return dict(hz=round(1./self.dt),n=len(y),mean_N=np.mean(y),peak_N=y.max(),
                    p95_N=np.percentile(y,95),in_band=np.mean(on),off=np.mean(free),engaged=np.mean(self.held),
                    total_mm=travel.sum(),within_mm=travel[on[:-1]&on[1:]].sum(),
                    longest_lost_ms=1000*self.dt*longest(~on),high_ms=1000*self.dt*pressed.sum(),
                    compression_mm=1000*max(self.pressed,default=0.))
