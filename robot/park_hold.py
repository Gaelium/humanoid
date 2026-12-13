"""Optional F38r grip transition on the upright stick. SI time, loads in N."""
from .rack import RADIUS


def request(original,target,remaining):
    """Only applied during the close phase, never change the opening instant."""
    if target==original or remaining>=.250:
        return original
    if remaining<=.100:
        return target
    u=(.250-remaining)/.150
    return original+(target-original)*u**3*(10.+u*(-15.+6.*u))


class Hold:
    """Observe the last stationary 250 ms, without closing a loop on contact."""
    def __init__(self,mon,support,targets,trigger,checks,c):
        if (not support or c["tool"]!="stick" or not c["probe_force"]
                or c["park_request"] not in (18,24,36) or mon.b.d.squeeze!=36.):
            raise ValueError("Unsupported parking load")
        self.mon,self.support,self.targets,self.trigger=mon,support,targets,trigger
        self.reader=mon.audit.tags["b"]
        self.other=mon.audit.tags["a"]
        self.dt=mon.audit.dt
        self.length=round(.25/self.dt)
        self.stride=round(.0125/self.dt)
        if self.length!=20*self.stride:
            raise ValueError("Unregistered hold clock")
        checks["hold"]=self.out=dict(series=[],ticks=0,minimum_mm=1.e4,least_N=[1.e4,1.e4],
            upper_min_N=1.e4,lower_min_N=1.e4,lower_max_N=-1.e4,first_change_ms=None,
            min_spring_N=1.e4,max_spring_N=-1.e4,last=None)

    def observe(self,t,release):
        k=round((release-t)/self.dt)
        if not 0<k<=self.length:
            return
        m,r,other,out=self.mon,self.reader,self.other,self.out
        _,x,y,lp,lb,rp,rb=self.support.probe(t,m.pad_alias,self.targets)
        a,b=lp+lb,rp+rb
        mm=1000*self.trigger[0]
        upper=-.5*(r.a[0]+r.c[0])
        lower=-.5*(other.a[0]+other.c[0])
        ms=-1000*k*self.dt
        if upper<36.-1.e-9 and out["first_change_ms"] is None:
            out["first_change_ms"]=ms
        out["ticks"]+=1
        out["minimum_mm"]=min(out["minimum_mm"],mm)
        out["least_N"]=[min(out["least_N"][0],a),min(out["least_N"][1],b)]
        out["upper_min_N"]=min(out["upper_min_N"],upper)
        out["lower_min_N"]=min(out["lower_min_N"],lower)
        out["lower_max_N"]=max(out["lower_max_N"],lower)
        out["min_spring_N"]=min(out["min_spring_N"],-r.force)
        out["max_spring_N"]=max(out["max_spring_N"],-r.force)
        if k%self.stride==0 or k==1:
            # Start-of-step command and forces. Travel and deflection at end.
            sample=[ms,upper,lower,-r.force,a,b,mm,.5*(x+y)-1000*RADIUS*r.theta[0]]
            if k==1:
                out["last"]=sample
            else:
                out["series"].append(sample)
        for name,cond in (("hold_contact",min(a,b)<=.05),("hold_button",mm<2.),
                          ("hold_request",upper<=0. or lower!=36.)):
            if cond:
                m.events.setdefault(name,round(t+self.dt,6))
