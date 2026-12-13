"""Bimanual handling of connected or independent cut panels on a solid table."""
from dataclasses import dataclass

import numpy as np

from . import garment_pattern as shape,garment_path as path,fold_path
from .fingers import distance,tips
from .fold_score import touch_stats
from .ledger import digest,canonical
from .metrology import footprint


@dataclass
class Setup:
    c:dict
    pattern:shape.Pattern
    sheet:object
    x:np.ndarray

    def assembly_key(self):
        c=self.c
        return dict(pattern=self.pattern.identity(),sewn=c["sewn"],free=2.*c["radius"],
                    stiffness=c["seam_k"] if c["sewn"] else None,
                    damping=c["seam_tau"] if c["sewn"] else None)

    def geometry(self):
        return [self.sheet.hash(),[(0.,0.,-.020,.30,.40,.020)],[t.__dict__ for t in tips(self.c)*2],
                digest(self.x.astype("<f8").tobytes()),self.assembly_key()]


def build(c):
    if (not all(c[k] for k in ("self_collision","inspect_faces","face_trace","speed_gate","trace_digest"))
            or c.get("observe_rejection") or c.get("gather_probe") or c.get("accumulation")!="fixed"):
        raise ValueError("Keep the original full contact checks on both panels")
    p=shape.cut(c["item"],c["pitch"],c["diagonal"],c.get("scale",1.))
    sheet,x=p.panels(c["radius"])
    return Setup(c,p,sheet,x)


def observed_signals(readings,sewn):
    if readings.ndim!=2 or readings.shape[1]!=8:
        raise ValueError("Separate forces on two panels and four tips required")
    bottom,top=np.split(readings,2,axis=1)
    return (bottom+top if sewn else top),bottom,top


def contact(readings,c):
    """Integrate the two panel-specific magnitudes. Check release on both panels."""
    forces,bottom,top=observed_signals(readings,c["sewn"])
    dt=c["dt"]
    data,flags=touch_stats(forces,c)
    keep=slice(round(3.05/dt),round(3.35/dt))
    release=readings[round((fold_path.times(c)["duration"]-.50)/dt):]
    data.update(under_dwell_N=bottom[keep].max(),end_all_N=release.max(),
                under_impulse_Ns=dt*bottom[keep].sum(axis=0),top_impulse_Ns=dt*top[keep].sum(axis=0),
                under_peak_N=bottom.max(axis=0),top_peak_N=top.max(axis=0))
    if not c["sewn"] and data["under_dwell_N"]>=.05:
        flags.append("lower_bite")
    if data["end_all_N"]>.001 and "retained" not in flags:
        flags.append("retained")
    return data,flags


class Score:
    def __init__(self,setup):
        self.setup=setup
        self.c=setup.c
        self.n=n=setup.pattern.n
        self.p=setup.pattern
        self.time=fold_path.times(self.c)
        self.initial=setup.x
        self.tips=tips(self.c)*2
        start=self.initial[:n]
        self.side=[np.flatnonzero(sign*start[:,1]>0) for sign in (1,-1)]
        near=np.abs(start[:,0]-start[:,0].min())<1.e-7
        self.lead=[np.where(near&(sign*start[:,1]>=0))[0] for sign in (1,-1)]
        self.seam=setup.pattern.seam[0]
        self.mass=setup.pattern.panel.mass_fraction
        self.dwell=[]
        self.trace=[]
        self.patch=None
        self.tracking=np.zeros(2)
        self.transfer=np.zeros(2)
        self.drags=np.zeros(2)
        self.minpad=np.inf
        self.retreat=None
        self.extent=0.
        self.strain=0.
        self.last=None

    def observe(self,t,x,p,s):
        c=self.c
        n=self.n
        rise=(x-self.initial)[:,2].reshape(2,n)
        crest=np.stack([rise[:,ids].max(axis=1) for ids in self.side],axis=1)
        raised=(rise>=.025)@self.mass
        drift=np.linalg.norm(self.mass@(x[:n,:2]-self.initial[:n,:2]))
        self.drags=np.maximum(self.drags,[rise[0].max(),drift])
        d=np.stack([distance(x,pose,tip) for pose,tip in zip(p,self.tips)])
        self.minpad=min(self.minpad,d.min())
        self.retreat=d.min()-c["radius"]
        self.extent=max(self.extent,np.max(abs(x[:,:2])/[.30,.40]))
        self.strain=max(self.strain,np.max(abs(s.sheet.strain(x))))
        centers=p[:,:3].reshape(2,2,3).mean(axis=1)
        if 2.08-1.e-7<=t<=self.time["release"]-.05+1.e-7:
            if self.patch is None:
                offset=0 if c["sewn"] else n
                self.patch=[offset+np.where(pair[:,offset:].min(axis=0)<c["radius"]+.002)[0]
                            for pair in np.split(d,2)]
                self.anchor=[x[ids]-center for ids,center in zip(self.patch,centers)]
            for j,ids in enumerate(self.patch):
                if len(ids):
                    delta=x[ids]-centers[j]-self.anchor[j]
                    motion=np.percentile(np.linalg.norm(delta,axis=1),90)
                    target=self.tracking if t<3.350001 else self.transfer
                    target[j]=max(target[j],motion)
        low=x[:,2].min()-c["radius"]
        if 3.05-1.e-7<=t<=3.35+1.e-7:
            lead=np.stack([np.percentile(rise[:,ids],10,axis=1) for ids in self.lead],axis=1)
            free=np.stack([(rise[:,ids]>=.025).mean(axis=1) for ids in self.lead],axis=1)
            at_join=np.stack([rise[:,np.intersect1d(ids,self.seam)].max(axis=1) for ids in self.side],axis=1)
            self.dwell.append((crest,raised,lead,free,at_join,low))
        if round(t*100)%10==0 or t>=self.time["duration"]-1.e-7:
            self.trace.append([t,1000*centers[:,0].mean(),1000*centers[:,2].mean(),
                     *list(1000*crest.ravel()),*list(raised),1000*low,1000*drift])
        self.last=x

    def result(self,s,hand,m,events):
        c=self.c
        assert len(self.dwell)==31
        crest,raised,lead,free,at_join,low=[np.min(z,axis=0) for z in zip(*self.dwell)]
        use=slice(None) if c["sewn"] else slice(1,2)
        count=[len(ids) for ids in self.patch]
        readings=hand.signals.numpy()
        load,contact_events=contact(readings,c)
        events.extend(contact_events)
        x=self.last
        tri=s.sheet.triangles
        a,b=[footprint(x,tri,h)/footprint(self.initial,tri,h) for h in (.0005,.00025)]
        peak=hand.peak.numpy()
        m.update(**load,crest_mm=crest*1000.,raised=raised,hem10_mm=lead*1000.,hem_fraction=free,
                 join_crest_mm=at_join*1000.,whole_gap_mm=low*1000.,tracking_mm=1000.*self.tracking,
                 carry_motion_mm=1000.*self.transfer,lower_mm=1000.*self.drags,patch_size=count,
                 patch_under=[int(np.sum(ids<self.n)) for ids in self.patch],
                 edge_strain=self.strain,extent=self.extent,retreat_mm=1000.*self.retreat,
                 finger_gap_mm=1000.*self.minpad,peak_jaw_N=peak[0],peak_down_N=peak[1],
                 peak_torque_Nm=peak[2],roller_rad_s=peak[4],descent_m_s=peak[7],
                 projection=b,raster=abs(a-b),trace=self.trace,
                 endpoint_sha256=digest(x.astype("<f8").tobytes()))
        tests=[("raster",abs(a-b)>.01),("off_table",self.extent>=1.),("strain",self.strain>.25),
               ("finger_penetration",self.minpad<-.0005),("settle",m["end_speed95_m_s"]>.05),
               ("lift",crest[use].min()<.04 or raised[use].min()<.05),
               ("slide",not min(count) or self.tracking.max()>.012),("release",self.retreat<.080),
               ("second",not c["sewn"] and (self.drags[0]>=.008 or self.drags[1]>=.010))]
        events.extend(k for k,test in tests if test and k not in events)


def solve(c,row,capture=None):
    setup=build(c)
    mask=path.check(c)
    key=digest(canonical(setup.geometry()).encode())
    if not mask["feasible"]:
        row.update(assets_sha256=key,metrics=dict(reference=mask),events=["reference"],
                   outcome="fail",cause="planning")
        return
    from .fold_free import execute
    score=Score(setup)
    execute(c,row,capture,setup.sheet,setup.x,setup.pattern.n,score,mask,
            score.time["duration"],path.plan,panel=setup)
    assert row["assets_sha256"]==key
