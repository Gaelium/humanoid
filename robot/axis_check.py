"""Unloaded and blocked responses of one equalized rack in two engines."""
from types import SimpleNamespace
import time

import mujoco as mj
import numpy as np
import warp as wp

from .elastic import Rack,Drive,D,shaft,paired,LIMITS,moving_mass
from .ledger import digest
from .series import Reading,hub,Spec,R,SPRINGS
from .weave import device,timing

START=.012
SEAT=.003
K=30000.
B=80.
DURATION=2.


def seat(c):
    return SEAT+1.e-6*c.get("shift_um",0.)


def command(c):
    t=np.arange(round(DURATION/c["dt"]))*c["dt"]
    return np.where(t>=1.30-1.e-10,2.3,np.where(t>=.15-1.e-10,-c["pulse"],0.))


def builder(c):
    b=SimpleNamespace(jaw_series=Spec(**c["series"]),dt=c["dt"],start={},act=[],tendons=[])
    rotor=hub(b,"b",2*START)
    slides=[]
    for k,sign in (("bl",1),("br",-1)):
        b.act.append(f'<motor name="{k}" joint="{k}" gear="0"/>')
        slides.append(f'<body><joint name="{k}" type="slide" axis="0 {sign} 0" damping="18" '
                      f'frictionloss=".28"/><inertial mass="{moving_mass(c)}" pos="0 0 0" '
                      'diaginertia=".0001 .0001 .0001"/></body>')
        b.start[k]=START
    xml=(f'<mujoco><compiler angle="radian"/><option timestep="{b.dt}" gravity="0 0 0" integrator="implicitfast"/>'
         f'<worldbody>{rotor}{"".join(slides)}</worldbody><tendon>{"".join(b.tendons)}</tendon>'
         f'<actuator>{"".join(b.act)}</actuator></mujoco>')
    return b,xml


def native(c,pulse,check=None):
    b,xml=builder(c)
    m=mj.MjModel.from_xml_string(xml)
    np.testing.assert_allclose(m.joint("binput").range,[-.35,5.4],atol=1.e-12,rtol=0.)
    v=mj.MjData(m)
    for key,q in b.start.items():
        v.joint(key).qpos[0]=q
    mj.mj_forward(m,v)
    out={}
    if c.get("jaw_wire"):
        b.wrist_clock=SimpleNamespace(wire=c["jaw_wire"])
    reader=Reading(b,v,"b",out,c.get("jaw_tags"))
    signal=np.empty((len(pulse),5))
    loads=[v.joint(k).qfrc_applied for k in ("bl","br")]
    dt=b.dt
    if check is not None:
        check.bind(m,v,reader)
    limit=seat(c)
    for j,u in enumerate(pulse):
        q=reader.q[0]
        f=max(0.,K*(limit-q)-B*reader.u[0]) if q<limit else 0.
        loads[0][0]=loads[1][0]=f
        reader.a[0]=reader.c[0]=u
        reader.before()
        signal[j]=q,reader.u[0],R*reader.theta[0],R*reader.omega[0],f
        mj.mj_step(m,v)
        if check is not None:
            check.observe(j)
        reader.sample(j*dt,dt)
    return signal,out,digest(xml.encode())


@wp.kernel
def bench(rack:Drive,dt:D,mass:float,pulse:wp.array(dtype=D),samples:wp.array2d(dtype=D),limit:D):
    q=D(START)
    v=float(0.)
    for j in range(pulse.shape[0]):
        f=D(0.)
        if q<limit:
            f=wp.max(D(0.),D(K)*(limit-q)-D(B)*D(v))
        samples[j,0]=q
        samples[j,1]=D(v)
        samples[j,2]=D(R)*rack.state[0,0]
        samples[j,3]=D(R)*rack.state[0,1]
        samples[j,4]=f
        force=shaft(rack,0,j,dt,q,D(v),pulse[j])
        common,opening=paired(rack,0,float(dt),mass,0.,2.*v,wp.vec3(),wp.vec3(),float(force+f))
        v=opening
        q+=dt*D(v)


def reduce_trace(trace,dt,release=1.30):
    if not np.isfinite(trace).all():
        raise ValueError("Nonfinite velocity, position or force")
    hits=np.flatnonzero(trace[:,4]>0.)
    current=lambda a,b:trace[round(a/dt):round(b/dt)]
    return dict(touch_ms=hits[0]*dt*1000 if len(hits) else None,
                last_ms=hits[-1]*dt*1000 if len(hits) else None,
                seat_N=current(release-.20,release)[:,4].mean(),max_N=trace[:,4].max(),
                final_mm=trace[-1,0]*1000,close_mm=trace[:,0].min()*1000,
                shaft_peak=abs(trace[:,3]).max()*1000,slide_peak=abs(trace[:,1]).max()*1000,
                position_mm=trace[::round(.01/dt),0]*1000)


def compare(a,b,position,limit=SEAT):
    bad=[]
    for key,tolerance in (("touch_ms",10.),("last_ms",10.),("shaft_peak",2.),("slide_peak",2.),
                          ("seat_N",max(.25,.1*abs(a["seat_N"])))):
        if a[key] is None or b[key] is None or abs(a[key]-b[key])>tolerance:
            bad.append(key)
    if position>.5:
        bad.append("position")
    if any(d["final_mm"]<=1000.*limit or d["seat_N"]<=0. for d in (a,b)):
        bad.append("seating")
    return bad


def solve(c,row,capture=None):
    pulse=command(c)
    start=time.perf_counter()
    ref,ma,asset=native(c,pulse)
    perf=dict(native_s=time.perf_counter()-start)
    start=time.perf_counter()
    with device(c,250) as meter:
        coords=np.array([[-START,0.,0.],[START,0.,0.]])
        rack=Rack(c,coords,np.zeros((2,3)),np.zeros(2))
        values=wp.array(pulse,dtype=D)
        trace=wp.zeros((len(pulse),5),dtype=D)
        args=[rack.data,c["dt"],rack.mass,values,trace,seat(c)]
        wp.launch(bench,1,inputs=args)
        wp.synchronize_device()
        rack.reset()
        perf.update(setup_s=time.perf_counter()-start)
        with timing(meter,perf):
            wp.launch(bench,1,inputs=args)
            wp.synchronize_device()
        act=trace.numpy()
        readings={}
        flags=[]
        rack.score(readings,flags)
    perf.update(steps_s=len(pulse)/perf["wall_s"],sim_s_per_s=DURATION/perf["wall_s"])
    a=reduce_trace(ref,c["dt"])
    b=reduce_trace(act,c["dt"])
    pos=abs(ref[:,0]-act[:,0])*1000.
    events=compare(a,b,pos.max(),seat(c))
    native_flags=[k for k,(key,limit) in LIMITS.items() if ma.get(key,0.)>limit]
    m=dict(native=a,warp=b,native_drive=ma,warp_drive=readings["jaw_drive"][0],
           native_flags=native_flags,warp_flags=flags,position_mm=pos.max(),
           at_ms=np.argmax(pos)*c["dt"]*1000.,observations=len(pulse))
    if c.get("observe_scale"):
        m["seat"]={name:register(c,t) for name,t in (("native",ref),("warp",act))}
        if native_flags or flags:
            events.append("drive_limit")
        if max(abs(d["seat_N"]/c["pulse"]-1.) for d in (a,b))>(.2 if c["pulse"]<10 else .1):
            events.append("regulation")
    row.update(metrics=m,performance=perf,assets_sha256=asset,events=events,
               outcome="fail" if events else "pass",cause="simulation" if events else "none")


def register(c,signal):
    """The two equalized slides see the same nominal load on the symmetric stop."""
    spec=Spec(**c["series"])
    law=SPRINGS[spec.spring]
    dt=c["dt"]
    segment=signal[round(1.1/dt):round(1.3/dt)]
    q=segment[:,0]
    read=q[::round(.005/dt)]
    assert len(read)==40
    scale=1.e6/spec.scale_um
    codes=np.rint(scale*read).astype(int)
    stretch=(q-segment[:,2])*1000.
    load=segment[:,4]
    return dict(mean_mm=q.mean()*1000.,min_mm=q.min()*1000.,max_mm=q.max()*1000.,
                mean_read_mm=codes.mean()/scale*1000.,registers=np.unique(codes),
                changes=np.count_nonzero(np.diff(codes)),stretch_mm=stretch.mean(),
                beyond=np.mean(stretch>1000.*(law.dead+law.play)),
                lo_N=load.min(),hi_N=load.max(),sd_N=load.std())
