"""One-sided plate support bounds and complete contact chronology after opening."""
import math
import numpy as np
import mujoco as mj


def bounds(delta,axis_local,box,size,half,sides):
    """Millimeter lower bounds on the two face clearances along the plate axis.

    Project every backing primitive onto the plate axis. Accept either sign
    for the plate axis but require the two sides to straddle the same disc.
    A negative value need not indicate intersection.
    """
    radii=np.sum(np.abs(axis_local)*size,axis=1)
    z=axis_local[~box]
    radii[~box]=size[~box,1]*np.abs(z[:,2])+size[~box,0]*np.hypot(z[:,0],z[:,1])
    ext=radii+half
    separation=delta*np.where(sides==0,1.,-1.)
    orientation=1. if np.min(separation-ext)>=np.min(-separation-ext) else -1.
    edges=1000.*(orientation*separation-ext)
    return [edges[sides==i].min() for i in (0,1)]


def stable(first,mask,span):
    """Index starting the first interval clear for at least span sample periods."""
    if span<1:
        raise ValueError("Nonpositive duration")
    edges=np.diff(np.r_[False,mask[first:],False].astype(np.int8))
    opening=np.flatnonzero(edges==1)
    good=opening[np.flatnonzero(edges==-1)-opening>=span]
    return int(first+good[0]) if len(good) else None


def permanent(mask):
    """Index after the last failed sample, possibly just past the window."""
    failed=np.flatnonzero(~mask)
    return int(failed[-1])+1 if len(failed) else 0


def contact(forces,ms,step):
    """Independent check of legacy first-clear and recontact observations."""
    peak=forces.max(axis=1)
    free=peak<.05
    indices=np.flatnonzero(free)
    first=int(indices[0]) if len(indices) else len(ms)
    final=permanent(free)
    loads=np.where((np.arange(len(free))>=first)&~free,peak,0.)
    seen=loads>0.
    def time(i):
        return float(ms[i]) if i<len(ms) else None
    return dict(first_ms=time(first),clear_ms=time(final),returns=int(np.count_nonzero(seen[1:]&~seen[:-1])),
                maximum_N=loads.max(),loaded_ms=step*int(seen.sum()),last_sample_ms=ms[-1]),loads


def assess(forces,gap,leave,dt):
    """Input starts 50 ms before open, leave is the integer index of withdrawal."""
    step=dt*1000.
    n=len(forces)
    open_i=round(50/step)
    if (not math.isclose(open_i*step,50.) or not math.isclose(round(5/step)*step,5.) or
            forces.shape!=(n,2) or gap.shape!=(n,2) or not np.isfinite(forces).all() or
            not np.isfinite(gap).all() or forces.min()<0. or not 5*open_i<leave<n):
        raise ValueError("Invalid withdrawal window")
    ms=(np.arange(n)-open_i)*step
    old=5*open_i+1
    check,_=contact(forces[:old],ms[:old],step)
    out,loads=contact(forces,ms,step)
    free=forces.max(axis=1)<.05
    margin=gap.min(axis=1)
    pre=permanent(margin[:leave+1]>=2.)
    rem=permanent(margin>=2.)
    def time(i):
        return float(ms[i]) if i is not None and i<n else None
    def interval(t):
        return time(stable(open_i,free[:leave+1],round(t/step)))
    def observation(i):
        return [ms[i],*forces[i],*gap[i]]
    out.update(quiet5_ms=interval(5),quiet20_ms=interval(20),
        clearance_ms=time(pre) if pre<=leave else None,continuous_gap_ms=time(rem),
        samples=n,withdraw_ms=ms[leave],withdraw_min_mm=margin[leave:].min(),
        withdraw_peak_N=forces[leave:].max(),at_start=observation(leave),
        later_impulse_Ns=dt*loads.sum(),at_max=observation(int(np.argmax(loads))) if loads.any() else None,
        # The first 300 ms retain a 5 ms overview. Full-rate extrema remain above.
        trace=[observation(i) for i in range(0,min(7*open_i+1,n),round(5/step))])
    issues={}
    if out["quiet20_ms"] is None:
        issues["load_dwell"]=ms[leave]
    if pre>leave-round(20/step):
        issues["withdraw_margin"]=ms[leave]
    loaded=np.flatnonzero(~free[leave:])
    if len(loaded):
        issues["withdraw_load"]=ms[leave+loaded[0]]
    return out,check,issues


class Withdrawal:
    """Read integration-step contact forces and the geometry used by that solve."""
    def __init__(self,support,release,leave,end):
        self.s=support
        self.dt=support.dt
        self.begin=round((release-.05)/self.dt)
        self.leave=round(leave/self.dt)-self.begin
        self.open=release
        self.index=0
        self.forces=np.zeros((round(end/self.dt)-self.begin,2))
        self.gaps=np.empty_like(self.forces)
        self.ids=np.array(list(support.index))
        self.sides=np.array(list(support.index.values()))
        m=support.m
        kinds=m.geom_type[self.ids]
        self.box=kinds==int(mj.mjtGeom.mjGEOM_BOX)
        assert (self.box | (kinds==int(mj.mjtGeom.mjGEOM_CYLINDER))).all()
        assert m.geom_type[support.article]==int(mj.mjtGeom.mjGEOM_CYLINDER)
        assert set(self.sides)=={0,1}
        self.size=m.geom_size[self.ids]
        self.half=m.geom_size[support.article,1]
        self.wrench=np.zeros(6)

    def observe(self,i):
        j=i-self.begin
        if j<0:
            return
        if j!=self.index:
            raise ValueError("Missing release step")
        self.index+=1
        s=self.s
        v=s.v
        for a,(u,w) in enumerate(v.contact.geom):
            if u==s.article:
                u,w=w,u
            if w==s.article and u in s.index:
                mj.mj_contactForce(s.m,v,a,self.wrench)
                self.forces[j,s.index[u]]+=max(0.,self.wrench[0])
        direction=v.geom_xmat[s.article].reshape(3,3)[:,2]
        positions=(v.geom_xpos[self.ids]-v.geom_xpos[s.article])@direction
        local=direction@v.geom_xmat[self.ids].reshape(-1,3,3)
        self.gaps[j]=bounds(positions,local,self.box,self.size,self.half,self.sides)

    def finish(self,mon,checks):
        if self.index!=len(self.forces):
            raise ValueError("Truncated motion")
        result,check,issues=assess(self.forces,self.gaps,self.leave,self.dt)
        assert check.keys()==checks["recontact"].keys()
        for key,a in check.items():
            b=checks["recontact"][key]
            if a is None or b is None:
                assert a is b
            else:
                assert abs(a-b)<1.e-7,(key,a,b)
        checks["withdrawal"]=result
        for name,t in issues.items():
            mon.events.setdefault(name,self.open+.001*t)
