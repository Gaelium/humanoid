"""First positive compression of a blocked pair. No post-impact force law.

Angular speed and angle are positive towards increasing spring compression.
The motor and plate cases have the same entrance state. Disconnected inertia
is deliberately separated from the reflected motor parameters.
"""
# The friction in dry() is model M6 of BAM (https://github.com/Rhoban/bam at a3d02daa3d97c0af5736bc9f47b3209537db7141, Apache 2.0, see NOTICE). Changed by Gaelium: numbers rounded, formula written again for arrays, closing direction only.
import numpy as np

from . import load_stop
from .early_fit import Physical,STOP_TOL,combinations
from .hub_cell import PITCH
from .ledger import canonical,digest
from .pad_bridge import DRAWING
from .rack import RADIUS as R,EFFICIENCY,NO_LOAD,STALL
from .series import LIMIT,MOTORS,SPRINGS,CTRL

DAMP=SPRINGS["early"].drag
PLATES={"light":1.e-5,"heavy":5.e-5}
FORCE=36.
assert abs(PITCH-1000.*R)<1.e-12


def settings(c):
    load,eta,e=c["load_N"],c["eta"],c["error"]
    if not 0.<load<=36. or not 0.<eta<=1. or not 0.<=e<1.:
        raise ValueError("Invalid force transmission or fractional tolerance")
    needed=2.*R*load/eta
    limit=2.*R*FORCE
    lo,hi=needed/(1.-e),limit/(1.+e)
    center=(lo+hi)/2.
    feasible=hi>=lo-1.e-12
    return dict(required_Nm=needed,limit_Nm=limit,minimum_Nm=lo,maximum_Nm=hi,
                width_Nm=hi-lo,best_error=(limit-needed)/(limit+needed),
                possible_N=hi*(1.-e)*eta/(2*R),center_Nm=center if feasible else None,
                worst_pad_N=center*(1.-e)*eta/(2.*R) if feasible else None,
                peak_spring_N=center*(1.+e)/(2.*R) if feasible else None),([] if feasible else ["window"])


def dry(m,effort,load,v):
    """Vector evaluation of pendulum.Motor.dry on a positive closing stroke."""
    if not m.nonlinear:
        return np.full_like(v,m.friction)
    w=np.exp(-(v/.115928079)**9.98545980)
    opposing=effort*load<0.
    extra=np.where(opposing&(np.abs(effort)>np.abs(load)),.0006893798*load**2,
                   np.where(opposing&(np.abs(effort)<np.abs(load)),.0017805203*effort**2,0.))
    return (m.friction+abs(.1547038432*load-2.2651e-8*effort)
            +w*(3.60736e-8+abs(.257123022*load-.1445127085*effort)+extra))


def integral(g,q0,q1):
    """Joules through the two follower tracks, including the signed friction branch."""
    low=np.maximum(g.start/PITCH,np.asarray(q0).reshape(-1,1))
    high=np.maximum(low,np.asarray(q1).reshape(-1,1))
    a,b=np.sin(low),np.sin(high)
    elastic=.5*g.k*((g.r*b-g.gap)**2-(g.r*a-g.gap)**2)
    # Integral of sin²(q) and sin(q) over just the loaded part of each channel.
    edge=g.k*g.r*(g.r*(.5*(high-low)-.25*(np.sin(2.*high)-np.sin(2.*low)))-
                  g.gap*(np.cos(low)-np.cos(high)))
    return .001*elastic.sum(axis=1),.001*g.mu*edge.sum(axis=1)


def post_delay(g,c,s,dt):
    plant=c["plant"]
    method=c["method_stop"]
    released=plant=="plate"
    motor=None if released else MOTORS[plant]
    inertia=PLATES[method] if released else motor.inertia
    if not released and method not in ("coast","damp","brake"):
        raise ValueError("Unknown post-delay torque")
    if dt<=0. or dt>.0001:
        raise ValueError("Unknown compression timestep")
    w0=c["rate_mm_s"]/PITCH
    initial=.5*inertia*w0*w0
    limit=(c["stop"]-STOP_TOL)/PITCH
    threshold=g.inverse(s["trip_N"]-s["drag_N"])/PITCH
    q0=np.minimum(threshold+w0*c["lag_ms"]*.001,limit)
    hold=g.reaction(PITCH*q0)+DAMP*R*w0
    # Necessary torque excludes the nonnegative M6 load-friction increment.
    # This is a feasibility diagnostic for the idealized forced approach only.
    upper=min(LIMIT,CTRL-STALL*w0/NO_LOAD)
    required=2.*R*hold/EFFICIENCY
    margin={key:upper-required-p.friction-p.viscous*w0 for key,p in MOTORS.items()}
    q=q0.copy()
    v=np.full_like(q,w0)
    t=np.zeros_like(q)
    peak=hold.copy()
    energy=np.zeros((4,len(q)))
    hard=q>=limit
    eta=1. if released else EFFICIENCY

    def torque(x,w):
        F=g.reaction(PITCH*x)
        spring=2.*R*F
        damper=2.*R*R*DAMP*w
        load=spring+damper
        gear=load*(1./eta-1.)
        brake=np.zeros_like(w)
        friction=np.zeros_like(w)
        if motor is not None:
            if method=="brake":
                brake[:]=LIMIT
            elif method=="damp":
                brake=np.minimum(LIMIT,w*STALL/NO_LOAD)
            friction=motor.viscous*w+dry(motor,-brake,-load,w)
        resistance=load+brake+gear+friction
        return resistance/inertia,np.stack((damper,gear,friction,brake))

    steps=0
    while True:
        active=(~hard)&(v>0.)
        if not active.any():
            break
        # Predict the velocity loss at mid-step. Interpolate the first
        # endpoint with constant midpoint deceleration and exact v² distance.
        a0,_=torque(q,v)
        h=np.minimum(dt,v/np.maximum(a0,1.e-14))
        mid=np.minimum(limit,q+.5*h*(v-.25*h*a0))
        speed=np.maximum(0.,v-.5*h*a0)
        dec,loss=torque(mid,speed)
        if np.any(dec[active]<=0.):
            raise ArithmeticError("Stroke is not decelerating")
        step=np.minimum(dt,v/np.maximum(dec,1.e-14))
        new_v=np.where(step<dt,0.,np.maximum(0.,v-dec*dt))
        goal=q+.5*(v+new_v)*step
        hit=active&(goal>=limit)
        dq=np.where(active,np.minimum(goal,limit)-q,0.)
        new_v=np.where(hit,np.sqrt(np.maximum(0.,v*v-2.*dec*dq)),new_v)
        t+=np.where(hit,2.*dq/np.maximum(1.e-16,v+new_v),np.where(active,step,0.))
        energy+=loss*dq
        q=np.where(hit,limit,q+dq)
        v=np.where(active,new_v,v)
        hard|=hit
        peak=np.maximum(peak,g.reaction(PITCH*q)+DAMP*R*v)
        steps+=1
        if steps*dt>.5:
            raise ArithmeticError("Unresolved stroke")

    residual=.5*inertia*v*v
    elastic,track=integral(g,q0,q)
    error=abs(energy.sum(axis=0)+elastic+track+residual-initial)
    return dict(peak=peak,x=PITCH*q,at_delay=hold,delay_mm=PITCH*q0,
                extra=PITCH*(q-q0),hard=hard,over=hard|(peak>FORCE+1.e-9),
                missed=hard|(peak>s["task_N"]+1.e-9),kinetic=initial,
                work=np.vstack((elastic,track,energy,residual)),error=error,
                moving_ms=1000*t,inertia=inertia,margin=margin,steps=steps)


ENERGY=("spring","follower","damper","gear","motor_drag","brake","impact")


def evaluate(c):
    if c["task"]=="setting":
        return settings(c)
    if c["lag_ms"] not in (0.,5.125) or c["kg"] not in (0,10):
        raise ValueError("Unsupported trigger")
    g=Physical(c,combinations())
    base,_=load_stop.evaluate(dict(c,lag_ms=c["lag_ms"] or 1.))
    dt=.000002 if c["plant"]=="plate" else .0001
    a,b=[post_delay(g,c,base,h) for h in (dt,.5*dt)]
    if c["lag_ms"]:
        assert abs(base["elastic_plus_drag_N"]-max(b["at_delay"]))<1.e-8
        assert base["stop_count"]==sum(b["delay_mm"]>=base["limit_mm"])
    else:
        np.testing.assert_allclose(b["at_delay"],base["trip_N"],atol=1.e-8,rtol=0.)
    switch=np.logical_or.reduce([a[k]!=b[k] for k in ("hard","over","missed")])
    df=max(abs(a["peak"]-b["peak"]))
    dx=1000.*max(abs(a["x"]-b["x"]))
    err=1.e6*max(max(a["error"]),max(b["error"]))
    flags=[]
    if switch.any() or df>.02 or dx>2. or err>10.:
        flags.append("resolution")
    for name,k in (("hard_contact","hard"),("force","over"),("task","missed")):
        if b[k].any():
            flags.append(name)
    i=int(b["work"][-1].argmax() if b["hard"].any() else b["peak"].argmax())
    work={k:float(v*1000.) for k,v in zip(ENERGY,b["work"][:,i],strict=True)}
    peak=max(b["peak"])
    metrics=dict(trip_N=base["trip_N"],task_N=base["task_N"],max_at_delay_N=max(b["at_delay"]),
        corners=len(g.r),step_us=.5e6*dt,limit_mm=base["limit_mm"],stop_count=sum(b["hard"]),
        force_count=sum(b["over"]),task_count=sum(b["missed"]),corner=i,variation=g.variation[i],
        at_delay_mm=b["delay_mm"][i],at_delay_N=b["at_delay"][i],peak_N=b["peak"][i],
        maximum_mm=max(b["x"]),peak_before_stop_N=peak,maximum_extra_mm=max(b["extra"]),
        bounded_peak_N=None if b["hard"].any() else peak,position_delta_um=dx,peak_delta_N=df,
        start_mJ=b["kinetic"]*1000.,energy_mJ=work,maximum_impact_mJ=max(b["work"][-1])*1000.,
        time_ms=b["moving_ms"][i],longest_ms=max(b["moving_ms"]),inertia=b["inertia"],
        error_uJ=err,changed=switch.sum(),forced={k:int((v<0.).sum()) for k,v in b["margin"].items()},
        approach_room_Nm={k:min(v) for k,v in b["margin"].items()})
    return metrics,flags


def solve(c,row,capture=None):
    m,flags=evaluate(c)
    marker=[DRAWING,R,FORCE,PLATES,STALL,NO_LOAD,LIMIT,DAMP,EFFICIENCY,STOP_TOL]
    row.update(metrics=m,events=flags,assets_sha256=digest(canonical(marker).encode()),
               outcome="fail" if flags else "pass",
               cause="simulation" if "resolution" in flags else "mechanical" if flags else "none")
