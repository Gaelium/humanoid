"""Generate loose starts by bending the entire material. No marked pickups."""
import numpy as np

from .metrology import footprint


def pose(vertices,size,seed,amplitude,incline,base):
    """Developable surface, arc-length parameterized in a rotated material frame."""
    u=np.asarray(vertices)[:,:2]-np.asarray(size)*.5
    tilt=np.deg2rad(incline)
    axis=np.array([np.sin(tilt),np.cos(tilt)])
    along=u@axis
    # Fixed parameter interval also makes refinement independent of triangle order.
    width=size[1]
    half=np.linalg.norm(size)*.5
    locations=np.linspace(-half,half,2049)
    ds=locations[1]-locations[0]
    rng=np.random.default_rng(seed)
    phases=rng.uniform(-np.pi,np.pi,size=2)
    p=(locations[:-1]+.5*ds)*(2*np.pi/width)
    theta=amplitude*(.82*np.sin(1.72*p+phases[0])+.18*np.sin(2.91*p+phases[1]))
    tangent=np.column_stack([np.cos(theta),np.sin(theta)])
    curve=np.vstack([np.zeros((1,2)),np.cumsum(tangent,axis=0)*ds])
    lateral,z=[np.interp(along,locations,h) for h in curve.T]
    xy=u+(lateral-along)[:,None]*axis
    xy-=(xy.max(axis=0)+xy.min(axis=0))*.5
    return np.column_stack([xy,base+z-z.min()])


def start(sheet,c):
    if "overlap" in c:
        from .loosebend import overfold
        return overfold(sheet.vertices,c)
    return pose(sheet.vertices,c["size"],c["seed"],c["amplitude"],c["incline"],c["radius"]+.008)


def project(x,sheet,pitch=.0005):
    return footprint(x,sheet.triangles,pitch)/footprint(sheet.vertices,sheet.triangles,pitch)


def state(x,sheet,c,v):
    p,q=[project(x,sheet,h) for h in (.0005,.00025)]
    n=c["mesh"][1]
    return dict(coverage=q,raster=abs(p-q),height_mm=1000*np.ptp(x[:,2]),
                axial_span_mm=1000*np.ptp(x[:,0]),span_mm=1000*np.ptp(x[:,1]),
                hem_span_mm=1000*np.ptp(x[:n,1]),hem_height_mm=1000*x[:n,2].max(),
                far_span_mm=1000*np.ptp(x[-n:,1]),far_height_mm=1000*x[-n:,2].max(),
                hem_left_mm=1000*x[:n,1].min(),hem_right_mm=1000*x[:n,1].max(),
                hem_depth_mm=1000*np.percentile(x[:n,0],[10,50,90]),
                end_speed95_m_s=np.percentile(np.linalg.norm(v,axis=1),95))


def check(m,c):
    return [k for k,f in (("coverage",m["coverage"]>.90),("width",m["hem_span_mm"]>950*c["size"][1]),
             ("flat",m["height_mm"]<6.),("settle",m["end_speed95_m_s"]>.05),
             ("raster",m["raster"]>.01)) if f]


def solve(c,row,capture=None):
    import time
    from .textile import rectangle
    from .ledger import digest
    from .shell import Shell
    from .self_touch import SelfTouch
    from .traction import Load
    from .weave import device,timing
    sheet=rectangle(c["mesh"],c["size"],c.get("diagonal","alternate"))
    x=start(sheet,c)
    row["assets_sha256"]=digest(sheet.hash().encode()+x.astype("<f8").tobytes())
    initial=abs(sheet.strain(x)).max()
    group=round(.01/c["dt"])
    if group%60 or abs(group*c["dt"]-.01)>1.e-8:
        raise ValueError("Incompatible drop clock")
    begin=time.perf_counter()
    with device(c,640+len(x)//3) as meter:
        s=Shell(c,sheet,x)
        plane=Load(dict(c,task="pinch"),sheet)
        contact=SelfTouch(c,s)
        s.prepare(60,[plane,contact])
        perf=dict(setup_s=time.perf_counter()-begin)
        trace=[]
        extent=strain=0.
        n=c["mesh"][1]
        with timing(meter,perf):
            for j in range(201):
                if j:
                    for _ in range(group//60):
                        s.tick()
                x=s.positions()
                if s.high.numpy()[5]:
                    break
                extent=max(extent,(np.abs(x[:,:2])/[.30,.40]).max())
                strain=max(strain,abs(sheet.strain(x)).max())
                if not j%10:
                    trace.append([j*.01,project(x,sheet),1000*np.ptp(x[:n,1]),1000*np.ptp(x[:,2])])
                if meter and j%5==0:
                    meter.check()
        m,events=s.scores()
        steps=s.clock.numpy()[0]
        perf.update(steps_s=steps/perf["wall_s"],sim_s_per_s=steps*s.dt/perf["wall_s"])
        m.update(initial_strain=initial,edge_strain=strain,extent=extent,area_history=trace)
        if steps!=group*200:
            events.append("clock")
        if initial>=.05:
            events.append("initial")
        if extent>=1:
            events.append("off_table")
        if strain>.25 and "strain" not in events:
            events.append("strain")
        numerical=bool(events)
        if not {"solver","clock"}.intersection(events):
            result=state(x,sheet,c,s.v.numpy())
            m.update(result)
            m.update(near_profile_mm=np.round(1000*x[:n],2),far_profile_mm=np.round(1000*x[-n:],2))
            events.extend(check(result,c))
        row.update(metrics=m,performance=perf,events=events,outcome="fail" if events else "pass",
                   cause="simulation" if numerical or "raster" in events else "scenario" if events else "none")
