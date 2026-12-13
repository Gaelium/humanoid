"""F39o. Passive force closure on a two-slide stop in native MuJoCo."""
import numpy as np

from .axis_check import native,command,reduce_trace,LIMITS,seat
from .series import R


class Transmission:
    def __init__(self,n):
        self.trace=np.empty((n,5))

    def bind(self,m,v,r):
        self.reader=r
        self.force=v.qfrc_passive
        self.l,self.r,self.o=(m.joint(name).dofadr[0] for name in ("bl","br","binput"))
        self.drag=m.dof_damping[self.o]
        assert m.dof_damping[self.l]==m.dof_damping[self.r]==18.

    def observe(self,j):
        # Native passive generalized forces include the individual joint dampers.
        r=self.reader
        a=self.force[self.l]+18.*r.previous
        b=self.force[self.r]+18.*r.previous
        rotor=-(self.force[self.o]+self.drag*r.v)/(2.*R)
        u=r.force
        self.trace[j]=a,b,rotor,u,max(abs(a-u),abs(b-u),abs(rotor-u))


def pulse(c):
    if c["pulse"]!=1.07:
        return command(c),1.30
    x=command(c)
    step=round(1./c["dt"])
    mark=round(1.3*step)
    return np.concatenate((x[:mark],np.full(round(1.55*step),-1.07),x[mark:])),2.85


def solve(c,row,capture=None):
    commands,release=pulse(c)
    guard=Transmission(len(commands))
    q,drive,asset=native(c,commands,guard)
    dt=c["dt"]
    r=reduce_trace(q,dt,release)
    force=guard.trace
    assert np.isfinite(force).all()
    mismatch=force[:,4].max()
    ix=force[:,4].argmax()
    a,b=round((release-.2)/dt),round(release/dt)
    readings=q[a:b:round(.005/dt),0]
    assert len(readings)==40
    codes=np.rint(10000.*readings)
    target=c["pulse"]
    error=r["seat_N"]/target-1.
    prior=[k for k,(key,limit) in LIMITS.items() if drive.get(key,0.)>limit]
    if abs(error)>(.2 if target<10. else .1):
        prior.append("regulation")
    if r["touch_ms"] is None or r["final_mm"]<=1000.*seat(c) or r["seat_N"]<=0.:
        prior.append("seating")
    flags=list(prior)
    if mismatch>1.e-5:
        flags.append("transmission")
    if r["max_N"]>36.:
        flags.append("stop_load")
    if drive["deflection_mm"]>2.65:
        flags.append("hard_stop")
    pos=q[:,0]-q[:,2]
    segment=np.s_[a:b]
    samples=np.arange(0,len(q),round(.02/dt))
    m=dict(native=r,native_drive=drive,original=prior,release_s=release,overshoot_N=r["max_N"]-target,
           error=error,observations=len(q),peak_error_nN=mismatch*1.e9,error_step=ix,
           max_at_ms=q[:,4].argmax()*dt*1000.,peak_sample=force[ix],
           seat_min_N=q[segment,4].min(),seat_max_N=q[segment,4].max(),seat_sd_N=q[segment,4].std(),
           series_N=-force[segment,3].mean(),extension_mm=1000.*pos[segment].mean(),
           codes=np.unique(codes).astype(int),changes=np.count_nonzero(np.diff(codes)),
           track=np.column_stack([samples*dt,1000.*pos[samples],-force[samples,3],q[samples,4]]))
    if c.get("count_trace"):
        # The legacy codes field always measures against the same 100 µm ruler.
        increment=c["series"]["scale_um"]
        m["count_trace"]=dict(um=increment,codes=np.rint((1.e6/increment)*readings).astype(int))
    row.update(assets_sha256=asset,metrics=m,outcome="fail" if flags else "pass",
               cause="simulation" if "transmission" in flags else "control" if "regulation" in flags
               else "mechanical" if flags else "none",events=flags)
