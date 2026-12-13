"""Two free dry articles. Close both hands, transport one, open and retreat."""
import numpy as np

from .fingers import blend,distance,fabric,tips
from .fold_path import check_path,velocity
from .fold_score import longest_miss
from .stack_measure import register


def objects(c):
    if c["layers"]!=2 or c["spacing"]<=c["size"][0] or c.get("slack"):
        raise ValueError("Need two initially separate flat pieces")
    sheet,x,n=fabric(c)
    x[:n,0]+=c["spacing"]*.5
    x[n:,0]-=c["spacing"]*.5
    x[n:,2]=x[:n,2]
    return sheet,x,n


def times():
    return dict(lift=5.10,carry=5.40,crest=7.90,down=11.20,
                release=11.36,retreat=12.66,duration=14.78)


def request(c,t):
    w=times()
    length=c["size"][0]
    t=np.asarray(t,dtype=float)
    if c["carry"] not in ("leading","middle"):
        raise ValueError("Unknown path")
    edge=c["carry"]=="leading"
    pick=length*.5-.001 if edge else 0.
    apex=.194 if edge else .129
    lateral=(length-.002) if edge else 0.
    approach=blend(t,.10,.52)
    pinch=blend(t,.68,1.68)
    lift=blend(t,1.87,w["lift"])
    move=blend(t,w["carry"],w["crest"])
    lower=blend(t,w["crest"],w["down"])
    release=blend(t,w["release"],w["release"]+1.22)
    leave=blend(t,w["retreat"],w["retreat"]+1.50)
    gap=c.get("opening",.036)*(1.-pinch)+.0008*(pinch-release)+c["release_gap"]*release
    effort=blend(t,1.55,1.75)-blend(t,w["release"]-.05,w["release"]+.04)
    spin=c.get("spin",5.)*(blend(t,.64,.84)-blend(t,1.52,1.71))
    shift=(move-.5)*c["spacing"]+pick+(lower-move)*lateral
    arc=apex*lift+(.016-apex)*lower+.103*leave
    out=[]
    for hand in (1,-1):
        for side,tip in zip((-1,1),tips(c)):
            x=shift+side*(.5*gap+tip.support[0])
            z=2*c["radius"]+tip.support[2]+arc+.08*int(c.get("hover",False))
            z+=(.020*(1.-approach)-c.get("preload",1.8)/tip.kz*approach)*(1.-lift)
            y=np.full_like(x,hand*c["half_span"])
            out.append(np.stack([x,y,z,side*c.get("squeeze",2.3)*effort,side*spin*int(tip.drive)],axis=-1))
    return np.stack(out,axis=-2)


def trajectory(c,dt):
    return request(c,np.arange(round(times()["duration"]/dt)+1)*dt)


def plan(c):
    q=trajectory(c,c["dt"])
    return q,velocity(q,c["dt"])


def touches(signals,dt,w):
    if signals.shape[1]!=8:
        raise ValueError("Missing per-article contacts")
    receiving=signals[:,:4]
    moving=signals[:,4:]
    both=moving.reshape(len(moving),2,2).min(axis=2)>=.05
    a,b,d=map(lambda t:round(t/dt),(w["lift"],w["carry"],w["release"]-.05))
    keep=both[a:b].mean(axis=0)
    fraction=both[b:d].mean(axis=0)
    miss=np.array([longest_miss(k) for k in both[b:d].T])*dt*1000
    clear=signals[-round(.5/dt):].max()
    return dict(hold_fraction=keep,carry_fraction=fraction,longest_gap_ms=miss,end_force_N=clear,
                lower_force_N=receiving.max(),upper_force_N=moving.max())


class Stacking:
    def __init__(self,c,sheet,x,n):
        self.c=c
        self.time=times()
        self.sheet=sheet
        self.x0=x.copy()
        self.n=n
        self.tips=tips(c)*2
        self.weights=2*sheet.mass_fraction[:n]
        self.trace=[]
        self.hold=[]
        self.drift=np.zeros(2)
        self.patch=None
        self.lower_drift=self.lower_rise=self.extent=self.strain=0.
        self.retreat=self.nearest=1.

    def observe(self,t,x,p,s):
        c=self.c
        w=self.time
        n=self.n
        bottom=x[:n]
        top=x[n:]
        delta=bottom-self.x0[:n]
        drift=1000*np.linalg.norm(self.weights@delta[:,:2])
        self.lower_drift=max(self.lower_drift,drift)
        self.lower_rise=max(self.lower_rise,1000*delta[:,2].max())
        self.extent=max(self.extent,(np.abs(x[:,:2])/[.30,.40]).max())
        self.strain=max(self.strain,abs(self.sheet.strain(x)).max())
        height=1000*(top[:,2].min()-c["radius"])
        if w["lift"]-1.e-8<=t<=w["carry"]+1.e-8:
            self.hold.append(height)
        d=np.stack([distance(x,pose,tip) for pose,tip in zip(p,self.tips)])
        self.nearest=min(self.nearest,d.min())
        self.retreat=d.min()-c["radius"]
        centers=p[:,:3].reshape(2,2,3).mean(axis=1)
        if 2.08-1.e-8<=t<=3.35+1.e-8:
            if self.patch is None:
                self.patch=[np.where(pair.min(axis=0)<c["radius"]+.002)[0]
                            for pair in d[:,n:].reshape(2,2,-1)]
                self.offset=[top[ids]-center for ids,center in zip(self.patch,centers)]
            for j,ids in enumerate(self.patch):
                if len(ids):
                    rel=top[ids]-centers[j]-self.offset[j]
                    self.drift[j]=max(self.drift[j],1000*np.percentile(np.linalg.norm(rel,axis=1),90))
        if round(t*100)%10==0 or abs(t-w["duration"])<1.e-8:
            self.trace.append([t,1000*centers[:,0].mean(),1000*centers[:,2].mean(),
                               *list(1000*(self.weights@top)),height,drift,1000*delta[:,2].max()])

    def result(self,s,hand,m,events):
        peak=hand.peak.numpy()
        m.update(**register(s.positions(),self.sheet,self.n),**touches(hand.signals.numpy(),s.dt,self.time),
                 lower_drift_mm=self.lower_drift,lower_rise_mm=self.lower_rise,
                 hold_min_mm=min(self.hold),tracking_mm=self.drift,patch_size=list(map(len,self.patch)),
                 curve=self.trace,retreat_mm=1000*self.retreat,extent=self.extent,edge_strain=self.strain,
                 finger_gap_mm=1000*self.nearest,peak_jaw_N=peak[0],peak_down_N=peak[1],
                 peak_torque_Nm=peak[2],motor_Nm=peak[3],roller_rad_s=peak[4],descent_m_s=peak[7])
        tests=[("raster",m["raster"]>.01),("off_table",self.extent>=1.),("strain",self.strain>.25),
               ("finger_penetration",self.nearest<-.0005),("settle",m["end_speed95_m_s"]>.05),
               ("bottom",self.lower_rise>8. or self.lower_drift>10.),("lower_touch",m["lower_force_N"]>.05)]
        if self.c.get("hover"):
            tests.extend([("touch",max(m["upper_force_N"],m["lower_force_N"])>.001),
                          ("overlap",m["overlap"]>0.)])
        else:
            tests.extend([("lift",m["hold_min_mm"]<10.),("dwell",min(m["hold_fraction"])<.90),
                          ("lost_grasp",min(m["carry_fraction"])<.90 or max(m["longest_gap_ms"])>=60.),
                          ("slide",min(m["patch_size"])==0 or max(self.drift)>12.),
                          ("release",self.retreat<.08 or m["end_force_N"]>.001),
                          ("center",m["center_mm"]>15.),("alignment",m["p90_mm"]>30.),
                          ("coverage",min(m["lower_area"],m["upper_area"])<.90),
                          ("overlap",m["iou"]<.70 or m["overlap"]<.80),("order",m["ordered"]<.97),
                          ("height",m["height_mm"]>20.)])
        events.extend(k for k,reject in tests if reject and k not in events)


def solve(c,row,capture=None):
    from .fold_free import execute
    if not c["self_collision"] or not c["inspect_faces"]:
        raise ValueError("Stacking requires article and surface collision")
    sheet,x,n=objects(c)
    mask=check_path(c,trajectory(c,.005),.005)
    execute(c,row,capture,sheet,x,n,Stacking(c,sheet,x,n),mask,times()["duration"],plan)
