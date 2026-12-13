"""F39y. Predictive discrimination of two low-force slide models, all SI."""
from math import exp, radians, sin

G=9.81
VISCOUS=18.
CAP=.28
IMP=.90
DECAY=2./(.95*.020)
FIRST=.25
LAST=2.25


def load(mass,angle):
    force=G*mass*sin(radians(angle))
    if not (.01<mass<1. and abs(angle)<30. and abs(force)<CAP):
        raise ValueError("Requires a sub-limit tilt")
    return force


def continuous(mass,angle,t):
    """From rest under constant subthreshold force, soft law."""
    force=load(mass,angle)
    damping=(1.-IMP)*VISCOUS+IMP*mass*DECAY
    v=(1.-IMP)*force/damping
    tau=mass/damping
    return v*(t-tau*(1.-exp(-t/tau)))


def scene(mass,angle,dt):
    from math import cos
    unit=(cos(radians(angle)),0.,-sin(radians(angle)))
    x=" ".join(f"{t:.17g}" for t in unit)
    return (f'<mujoco><option integrator="implicitfast" timestep="{dt:.17g}" gravity="0 0 {-G}"/>'
            f'<worldbody><body><joint name="guide" type="slide" axis="{x}" damping="{VISCOUS}" '
            f'frictionloss="{CAP}"/><inertial mass="{mass:.17g}" pos="0 0 0" '
            'diaginertia=".0001 .0001 .0001"/></body></worldbody></mujoco>')


def solve(c,row,capture=None):
    import mujoco as mj
    from .ledger import digest
    if capture:
        raise ValueError("Use the calculated travel chart")
    mass=c["mass_g"]*.001
    dt=c["dt"]
    angle=c["angle_deg"]
    xml=scene(mass,angle,dt)
    model=mj.MjModel.from_xml_string(xml)
    data=mj.MjData(model)
    assert abs(model.dof_solimp[0,0]-IMP)<1.e-12
    assert abs(2./(model.dof_solimp[0,1]*model.dof_solref[0,0])-DECAY)<1.e-10
    f=load(mass,angle)
    step=dt/mass
    x=v=a=u=err=peak=0.
    samples=[]
    ticks=round(.25/dt)
    assert abs(ticks*dt-.25)<1.e-12
    for i in range(1,9*ticks+1):
        mj.mj_step(model,data)
        drag=IMP*(f+(mass*DECAY-VISCOUS)*v)
        v=(v+step*(f-min(CAP,max(-CAP,drag))))/(1.+VISCOUS*step)
        x+=dt*v
        w=u+step*f
        limit=step*CAP
        u=(w-min(limit,max(-limit,w)))/(1.+VISCOUS*step)
        a+=dt*u
        observed=float(data.qpos[0])
        err=max(err,abs(x-observed))
        peak=max(peak,abs(drag))
        if i%ticks==0:
            samples.append([i*dt,1000.*observed,1000.*x,1000.*a,1000.*continuous(mass,angle,i*dt)])
    travel=[q-p for p,q in zip(samples[0][1:],samples[-1][1:],strict=True)]
    native,soft,hard,exact=travel
    events=[]
    if err>.00001 or abs(native-exact)>.01 or abs(soft-exact)>.01 or abs(hard)>.01:
        events.append("slide_error")
    if peak>=CAP or data.time<LAST-1.e-8 or data.time>LAST+1.e-8:
        events.append("slide_domain")
    row.update(assets_sha256=digest(xml.encode()),metrics=dict(force_N=f,drag_peak_N=peak,time_s=data.time,
               peak_error_um=1.e6*err,native_mm=native,soft_mm=soft,hard_mm=hard,
               exact_mm=exact,samples=samples),events=events,outcome="fail" if events else "pass",
               cause="simulation" if events else "none")
