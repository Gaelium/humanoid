"""Contact, transfer, exposure and registration on the ordinary-surface bimanual rig."""
import numpy as np

from .fingers import distance,tips
from .fold_path import times
from .metrology import footprint


def placement(x,reference,shape):
    nx,ny=shape
    mid=nx//2
    if nx%2!=1:
        raise ValueError("Need a material line at mid-length")
    grid=x.reshape(nx,ny,3)
    a=grid[:mid]
    b=grid[-mid:][::-1]
    original=reference.reshape(nx,ny,3)
    far=original[-mid:][::-1]
    delta=1000*np.linalg.norm(a[:,:,:2]-b[:,:,:2],axis=2)
    shift=1000*np.linalg.norm(b[:,:,:2]-far[:,:,:2],axis=2)
    return dict(fold_mm=np.median(delta),p90_mm=np.percentile(delta,90),worst_mm=delta.max(),
                stationary_mm=np.median(shift),far_edge_mm=np.percentile(shift[0],90),
                across=np.mean(a[:,:,0]>original[mid,:,0].mean()),
                above=np.mean(a[:,:,2]>b[:,:,2]),hem_mm=np.percentile(delta[0],90),
                ridge_mm=1000*np.max(grid[:,:,2]),near_edge_mm=1000*a[0].mean(axis=0),
                far_end_mm=1000*b[0].mean(axis=0))


def longest_miss(good):
    changes=np.diff(np.r_[0,(~good).astype(np.int8),0])
    start=np.where(changes==1)[0]
    length=np.where(changes==-1)[0]-start
    return int(length.max(initial=0))


def touch_stats(signals,c):
    w=times(c)
    dt=c["dt"]
    end=w["release"]-.05
    def interval(a,b):
        return signals[round(a/dt):round(b/dt)]
    hold=interval(3.05,3.35)
    carry=interval(3.35,end)
    flags=[]
    keep=hold.reshape(len(hold),2,2).min(axis=2)
    both=carry.reshape(len(carry),2,2).min(axis=2)
    dwell=np.mean(keep>=.05,axis=0)
    held=np.mean(both>=.05,axis=0)
    gap=np.array([longest_miss(g>=.05)*1000*dt for g in both.T])
    first=np.where((signals.min(axis=1)>=.05)&(np.arange(len(signals))<round(end/dt)))[0]
    overlap=np.where((signals.max(axis=1)>.001)&(np.arange(len(signals))>=round(w["release"]/dt)))[0]
    last=overlap[-1]*dt if len(overlap) else None
    clear=signals[round((w["duration"]-.5)/dt):].max()
    if min(dwell)<.90:
        flags.append("dwell")
    if min(held)<.90 or max(gap)>=60.:
        flags.append("lost_fold")
    if clear>.001:
        flags.append("retained")
    return dict(hold_fraction=dwell,carry_fraction=held,longest_gap_ms=gap,
                last_touch_s=last,first_all_s=first[0]*dt if len(first) else None,
                end_force_N=clear,contact_max_N=signals.max(axis=0)),flags


class Score:
    def __init__(self,c,sheet,x):
        self.c=c
        self.time=times(c)
        self.tips=tips(c)*2
        self.x0=x
        self.sheet=sheet
        self.ny=c["mesh"][1]
        self.trace=[]
        self.patch=None
        self.dwell=[]
        self.drift=np.zeros(2)
        self.transfer=np.zeros(2)
        self.edge=0.
        self.minpad=1.
        self.retreat=0.
        self.peak=0.
        self.hem=[]
        self.ends=[]
        self.sections=[]

    def observe(self,t,x,p,s):
        self.sample(t,x,p)

    def sample(self,t,x,p):
        dist=np.stack([distance(x,pose,tip) for pose,tip in zip(p,self.tips)])
        self.minpad=min(self.minpad,dist.min())
        self.retreat=dist.min()-self.c["radius"]
        self.edge=max(self.edge,(np.abs(x[:,:2])/[.30,.40]).max())
        self.peak=max(self.peak,abs(self.sheet.strain(x)).max())
        d=x[:,2]-self.x0[:,2].min()
        up=d>.025
        fraction=self.sheet.mass_fraction@up
        centers=p[:,:3].reshape(2,2,3).mean(axis=1)
        sides=np.array([d[self.x0[:,1]*side>0].max() for side in [1,-1]])
        if 3.05-1.e-8<=t<=3.35+1.e-8:
            self.dwell.append([*sides,fraction])
        if 2.08-1.e-8<=t<=self.time["release"]-.05:
            if self.patch is None:
                self.patch=[np.where(pair.min(axis=0)<self.c["radius"]+.002)[0]
                            for pair in dist.reshape(2,2,-1)]
                self.anchor=[x[ids]-center for ids,center in zip(self.patch,centers)]
            for j,ids in enumerate(self.patch):
                if len(ids):
                    rel=x[ids]-centers[j]-self.anchor[j]
                    shift=np.percentile(np.linalg.norm(rel,axis=1),90)*1000
                    target=self.drift if t<3.350001 else self.transfer
                    target[j]=max(target[j],shift)
        hem=x[:self.ny]
        span=np.ptp(hem[:,1])
        supported=np.mean(hem[:,2]>.025+self.c["radius"])
        if abs(t-3.05)<1.e-7 or abs(t-self.time["start"])<1.e-7:
            self.hem.append([t,1000*span,supported,1000*hem[:,2].min()])
        count=round(t*100)
        if count%10==0 or abs(t-self.time["duration"])<1.e-6:
            self.ends.append([t,*1000*x[-self.ny:].mean(axis=0)])
            self.trace.append([t,1000*centers[:,0].mean(),1000*centers[:,2].mean(),1000*hem[:,0].mean(),
                               1000*hem[:,2].mean(),1000*span,supported,1000*d.max(),fraction])

        if self.c.get("profiles"):
            w=self.time
            times=(1.6,2.08,3.35,w["crest"],w["down"],w["release"]+.55,w["retreat"],w["retreat"]+.46,w["duration"])
            if any(abs(t-u)<1.e-6 for u in times):
                line=int(np.argmin(abs(self.x0[:self.ny,1]-centers[1,1])))
                section=x[line::self.ny]
                self.sections.append(dict(t=t,row=line,material_mm=np.round(1000*section,2),
                                         tips_mm=np.round(1000*p[2:4,:3],2)))

    def result(self,s,hand,m,events):
        x=s.positions()
        c=self.c
        reads=hand.signals.numpy()
        start=round(self.time.get("prep",0.)/c["dt"])
        if start:
            m.update(precontact_N=reads[:start].max())
        if c.get("hover"):
            if reads.max()>.001:
                events.append("touch")
            m.update(hover_N=reads.max())
        else:
            stats,flags=touch_stats(reads[start:],c)
            events.extend(flags)
            m.update(**stats)
        a,b=[footprint(x,self.sheet.triangles,h)/self.sheet.area for h in (.0005,.00025)]
        a0=footprint(self.x0,self.sheet.triangles,.00025)/self.sheet.area
        a,b=a/a0,b/a0
        high=np.min(self.dwell,axis=0)
        patches=list(map(len,self.patch))
        peak=hand.peak.numpy()
        m.update(hold_min_mm=1000*high[:2],mass_fraction=high[2],projection=b,raster=abs(a-b),
                 tracking_mm=self.drift,carry_motion_mm=self.transfer,patch_size=patches,
                 retreat_mm=1000*self.retreat,edge_strain=self.peak,extent=self.edge,
                 finger_gap_mm=self.minpad*1000,hemlines=self.hem,curve=self.trace,
                 peak_jaw_N=peak[0],peak_down_N=peak[1],peak_torque_Nm=peak[2],motor_Nm=peak[3],
                 roller_rad_s=peak[4],vertical_mm=peak[5]*1000,axial_mm=peak[6]*1000,
                 descent_m_s=peak[7],jaw_ground_m_s=peak[8])
        if c.get("profiles"):
            m.update(far_curve=self.ends,sections=self.sections)
        tests=[("raster",abs(a-b)>.01),("off_table",self.edge>=1),("strain",self.peak>.25),
               ("finger_penetration",self.minpad<-.0005),("settle",m["end_speed95_m_s"]>.05)]
        if not c.get("hover"):
            tests.extend([("lift",min(high[:2])<.04 or high[2]<.05),
                          ("slide",min(patches)==0 or max(self.drift)>12.),
                          ("release",self.retreat<.08)])
        self.finish(x,m,tests)
        events.extend(k for k,test in tests if test and k not in events)

    def finish(self,x,m,tests):
        m.update(**placement(x,self.x0,self.c["mesh"]))
        m.update(useful_alignment=m["fold_mm"]<=15 and m["p90_mm"]<=30 and m["stationary_mm"]<=15)
        tests.extend([("alignment",m["fold_mm"]>45 or m["p90_mm"]>80),
                      ("anchor",m["stationary_mm"]>45),("incomplete",m["across"]<.85),
                      ("ordering",m["above"]<.85),("area",not .43<=m["projection"]<=.62)])
