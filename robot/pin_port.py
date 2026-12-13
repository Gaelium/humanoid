"""F39r. Direct circular drive with an independently observed peak force."""
import time
import numpy as np
import warp as wp

from . import axis_check as test
from .pin_bench import Transmission,pulse
from .pin_law import Pin,DAMPING
from .series import Spec,SPRINGS,R
from .elastic import Rack,D,LIMITS
from .weave import device,timing


def force_trace(c,x):
    """From pre-step states. Same signs as the two slides in virtual work."""
    s=Spec(**c["series"])
    stretch=x[:,0]-x[:,2]
    rate=x[:,1]-x[:,3]
    if s.cartridge:
        pin=Pin(s.cartridge)
        angle=abs(stretch)/R
        motion=np.sign(stretch*rate)
        arm=np.cos(angle)+pin.mu*motion*np.sin(angle)
        torque=sum(p.stiffness*p.radius**2*np.maximum(0.,np.sin(angle)-np.sin(p.angle)) for p in pin.parts)
        elastic=torque*arm/(2.*R)
        damping=DAMPING
    else:
        p=SPRINGS[s.spring]
        dx=np.maximum(0.,abs(stretch)-p.play)
        elastic=p.k*dx+(p.high-p.k)*np.maximum(0.,dx-p.dead)
        damping=p.drag
    return -np.copysign(elastic,stretch)-damping*rate


def flags(c,tr,drive):
    if tr["touch_ms"] is None or tr["seat_N"]<=0. or tr["final_mm"]<=1000.*test.seat(c):
        yield "seating"
    if abs(tr["seat_N"]/c["pulse"]-1.)>(.2 if c["pulse"]<10. else .1):
        yield "regulation"
    if tr["max_N"]>36.:
        yield "stop_load"
    if drive["deflection_mm"]>2.65:
        yield "hard_stop"
    for event,(key,limit) in LIMITS.items():
        if drive.get(key,0.)>limit:
            yield event


def observe(c,signal,release):
    s=Spec(**c["series"])
    dt=c["dt"]
    segment=signal[round((release-.20)/dt):round(release/dt)]
    pos=segment[:,0]
    stretch=pos-segment[:,2]
    knee=Pin(s.cartridge).parts[1].takeup if s.cartridge else SPRINGS[s.spring].dead+SPRINGS[s.spring].play
    codes=np.rint(pos[::round(.005/dt)]*(1.e6/s.scale_um)).astype(int)
    assert len(codes)==40
    return dict(codes=np.unique(codes),changes=np.count_nonzero(np.diff(codes)),
                mean_deflection_mm=1000.*stretch.mean(),secondary_fraction=np.mean(stretch>knee),
                lo_N=segment[:,4].min(),hi_N=segment[:,4].max())


def solve(c,row,capture=None):
    inputs,release=pulse(c)
    if "friction_model" in c:
        from .pin_friction import FrictionMeter
        guard=FrictionMeter(len(inputs))
    else:
        guard=Transmission(len(inputs))
    start=time.perf_counter()
    ref,ma,asset=test.native(c,inputs,guard)
    perf=dict(native_s=time.perf_counter()-start)
    start=time.perf_counter()
    with device(c,250) as meter:
        coords=np.array([[-test.START,0.,0.],[test.START,0.,0.]])
        rack=Rack(c,coords,np.zeros((2,3)),np.zeros(2))
        values=wp.array(inputs,dtype=D)
        trace=wp.zeros((len(inputs),5),dtype=D)
        args=[rack.data,c["dt"],rack.mass,values,trace,test.seat(c)]
        wp.launch(test.bench,1,inputs=args)
        wp.synchronize_device()
        rack.reset()
        perf.update(setup_s=time.perf_counter()-start)
        with timing(meter,perf):
            wp.launch(test.bench,1,inputs=args)
            wp.synchronize_device()
        act=trace.numpy()
        readings={}
        events=[]
        rack.score(readings,events)
    duration=release+.70
    perf.update(steps_s=len(inputs)/perf["wall_s"],sim_s_per_s=duration/perf["wall_s"])
    mb=readings["jaw_drive"][0]
    a,b=(test.reduce_trace(x,c["dt"],release) for x in (ref,act))
    pos=1000.*abs(act[:,0]-ref[:,0])
    agreement=test.compare(a,b,pos.max(),test.seat(c))
    passive=guard.trace[:,4].max()
    effort=force_trace(c,act)
    reduced=abs(float(np.max(abs(effort)))-mb["peak_N"])
    if max(passive,reduced)>1.e-5 or not np.isfinite([passive,reduced]).all():
        agreement.append("transmission")
    af=list(flags(c,a,ma))
    bf=list(flags(c,b,mb))
    assert set(events)<=set(bf)
    if "friction_model" in c:
        losses=guard.summarize(c,release,ref,act,effort)
        if max(losses["max_error_nN"])>1.e4:
            agreement.append("dry_prediction")
    combined=list(dict.fromkeys(agreement+af+bf))
    m=dict(native=a,warp=b,native_drive=ma,warp_drive=mb,native_flags=af,warp_flags=bf,
           agreement_flags=agreement,peak_error_nN=passive*1.e9,warp_error_nN=reduced*1.e9,
           position_mm=pos.max(),at_ms=pos.argmax()*c["dt"]*1000.,observations=len(inputs),release_s=release,
           seat=dict(native=observe(c,ref,release),warp=observe(c,act,release)))
    if "friction_model" in c:
        m["friction"]=losses
    row.update(metrics=m,performance=perf,assets_sha256=asset,events=combined,
               outcome="fail" if combined else "pass",cause="simulation" if agreement or af!=bf else
               "control" if "regulation" in combined else "mechanical" if combined else "none")
