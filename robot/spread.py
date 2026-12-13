"""From an unsupported loose drop through acquisition, spreading and setdown."""
import numpy as np

from .fingers import blend
from .fold_path import request as fold_request,times,check_path,velocity
from .fold_score import Score
from . import loose


PREP=3.80


def preparation(c):
    extra=c.get("drop_wait",0.)
    if extra not in (0.,1.):
        raise ValueError("Use the registered free-drop time")
    return PREP+extra


def request(c,t):
    """An unpinned drop followed by a 1.8 s descent precedes the ordinary pickup."""
    u=np.asarray(t,dtype=float)-preparation(c)
    w=times(c)
    v=dict(c,splay=0.,exit_offset=-c["size"][0]+c["inset"],height=.068)
    q=fold_request(v,u)
    hold=blend(u,w["start"],w["down"])
    lower=blend(u,w["crest"],w["down"])
    wide=blend(u,w["start"],w["crest"])
    q[...,0]+=(c["feed"]*(hold-lower))[...,None]
    q[...,1]+=((c["end_span"]-c["half_span"])*wide)[...,None]*np.array([1.,1.,-1.,-1.])
    q[...,2]+=.100 if c.get("hover") else .100*(1.-blend(u,-1.80,0.))[...,None]
    return q


def duration(c):
    return times(c)["duration"]+preparation(c)


def trajectory(c,dt):
    return request(c,np.arange(round(duration(c)/dt)+1)*dt)


def check(c):
    return check_path(c,trajectory(c,.005),.005)


def plan(c):
    q=trajectory(c,c["dt"])
    return q,velocity(q,c["dt"])


def widths(x,ny):
    ends=x.reshape(-1,ny,3)[[0,-1]]
    return 1000.*np.abs(ends[:,0,1]-ends[:,-1,1])


class Spreading(Score):
    def __init__(self,c,sheet,flat,x):
        super().__init__(c,sheet,flat)
        self.time["prep"]=preparation(c)
        self.initial=abs(sheet.strain(x)).max()
        self.history=[]
        self.drop=None
        self.original=None
        self.speeds=[]
        self.patch_probe=None
        if c.get("lift_probe"):
            from .lift_patch import Track
            self.patch_probe=Track()

    def observe(self,t,x,p,s):
        u=t-self.time["prep"]
        self.sample(u,x,p)
        if self.patch_probe:
            self.patch_probe.sample(self,u,x,p)
        until=self.time["prep"]-1.8
        if self.c.get("drop_wait") and 2.-1.e-7<=t<=until+1.e-7:
            v=s.v.numpy()
            self.speeds.append(np.percentile(np.linalg.norm(v,axis=1),95))
            if abs(t-2.)<1.e-7:
                self.original=loose.state(x,self.sheet,self.c,v)
                self.original["corners_mm"]=widths(x,self.ny)
        if abs(t-until)<1.e-7:
            self.drop=loose.state(x,self.sheet,self.c,s.v.numpy())
            self.drop["corners_mm"]=widths(x,self.ny)
        if round(t*100)%25==0 or any(abs(u-self.time[k])<1.e-7 for k in ("crest","down","duration")):
            self.history.append([t,loose.project(x,self.sheet),1000*np.ptp(x[:,2]),
                                 *widths(x,self.ny),1000*np.ptp(x[:self.ny,1]),
                                 1000*np.ptp(x[-self.ny:,1])])

    def result(self,s,hand,m,events):
        before=hand.signals.numpy()[:round(2./s.dt)]
        m.update(drop_contact_N=before.max(),initial_strain=self.initial,drop=self.drop,spread_history=self.history)
        if self.c.get("drop_wait"):
            assert len(self.speeds)==101 and self.original is not None
            recent=max(self.speeds[-11:])
            m.update(original_drop=self.original,checkpoints_m_s=self.speeds,
                     last_100ms_m_s=recent,persistent_rest=bool(recent<=.05))
        if self.c.get("observe_wait"):
            if self.c.get("drop_wait")!=1.:
                raise ValueError("The additional witness covers 2 through 3 seconds")
            contact=hand.signals.numpy()[round(2./s.dt):round(3./s.dt)]
            if len(contact)!=round(1./s.dt) or not np.isfinite(contact).all():
                raise ValueError("Incomplete extended drop trace")
            m.update(wait_contact_N=contact.max(),wait_samples=len(contact))
        super().result(s,hand,m,events)
        if self.patch_probe:
            self.patch_probe.finish(m,events)

    def finish(self,x,m,tests):
        ny=self.ny
        c=self.c
        delta=100.*(m["projection"]-self.drop["coverage"])
        m.update(corners_mm=widths(x,ny),height_mm=1000*np.ptp(x[:,2]),gain_pp=delta,
                 hem_span_mm=1000*np.ptp(x[:ny,1]),far_span_mm=1000*np.ptp(x[-ny:,1]),
                 start_flags=loose.check(self.drop,c))
        tests.extend([("input",bool(m["start_flags"])),("initial",self.initial>=.05),
                      ("early_touch",m["drop_contact_N"]>.001)])
        if c.get("observe_wait"):
            tests.append(("wait_touch",m["wait_contact_N"]>.001))
        if not c.get("hover"):
            tests.extend([("covered",m["projection"]<.90),("gain",delta<20.),
                          ("span",min(m["hem_span_mm"],m["far_span_mm"])<900*c["size"][1]),
                          ("ridge",m["height_mm"]>15.)])


def solve(c,row,capture=None):
    from .fold_free import execute
    from .fingers import fabric
    sheet,flat,n=fabric(c)
    x=loose.start(sheet,c)
    score=Spreading(c,sheet,flat,x)
    execute(c,row,capture,sheet,x,n,score,check(c),duration(c),plan)
