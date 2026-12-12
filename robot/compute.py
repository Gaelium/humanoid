"""Matched, stationary robot and free towel. No forced motion of the towel."""
import time

import mujoco as mj
import numpy as np

from . import thirds
from .machine import Servo
from .ledger import digest


def start(c):
    b,m,d,xml,p = thirds.build(c)
    servo = Servo(b,m,d)
    servo.drive(p.command(0.),close=p.jaws(0.,servo.gap()))
    return m,d,xml


def cpu(c,m,d):
    import copy
    perf = dict(device="CPU", precision="float64")
    steps = c["steps"]
    sample = copy.copy(d)
    mj.mj_step(m,sample,nstep=5)
    sample = copy.copy(d)
    start_time = time.perf_counter()
    mj.mj_step(m,sample,nstep=steps)
    perf["wall_s"] = time.perf_counter()-start_time
    # Check each step on a duplicate initial state, outside the timing window.
    high = np.zeros(6)
    initial = d.flexvert_xpos.copy()
    for i in range(steps):
        mj.mj_step(m,d)
        bad = not (np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all())
        high = np.fmax(high, [np.linalg.norm(d.flexvert_xpos-initial,axis=1).max(),
                              np.max(abs(d.flexedge_length/m.flexedge_length0-1)),
                              bad,d.nefc,d.ncon,np.sum(d.warning.number)])
        if bad:
            break
    if not np.array_equal(sample.qpos,d.qpos):
        high[2]=1.
    return perf,d.flexvert_xpos[None],np.array([d.time]),high


def parallel(c,m,d):
    import warp as wp
    import mujoco_warp as mw
    from .compute_watch import audit
    from .telemetry import Meter
    worlds = c["worlds"]
    monitor = Meter(650+worlds*14)
    perf = dict(precision="float32")
    try:
        setup = time.perf_counter()
        wm = mw.put_model(m)
        if c.get("atomic_order"):
            if worlds>1:
                raise ValueError("Full sorting exceeds laptop capacity")
            wm.opt.deterministic = int(mw.DeterminismType.ALL)
        else:
            wm.opt.deterministic = int(mw.DeterminismType.CONTACTS | mw.DeterminismType.CONSTRAINT)
        perf["deterministic_mask"] = wm.opt.deterministic
        def upload():
            return mw.put_data(m,d,nworld=worlds,nconmax=1024,njmax=1024)
        initial = wp.array(d.flexvert_xpos,dtype=wp.vec3)
        rest = wp.array(m.flexedge_length0,dtype=wp.float32)
        high = wp.zeros(6,dtype=wp.float32)

        def one(state):
            mw.step(wm,state)
            wp.launch(audit,(worlds,max(m.nq,m.nflexvert,m.nflexedge)),
                      inputs=[state.flexvert_xpos,state.flexedge_length,initial,rest,
                              state.qpos,state.qvel,state.nefc,state.nacon,state.overflow,high])
        warm = upload()
        one(warm)
        wp.synchronize_device(monitor.dev)
        del warm
        monitor.check()
        wd = upload()
        high.zero_()
        if wd.qpos.device != monitor.dev or wd.flexvert_xpos.device != monitor.dev:
            raise RuntimeError("Physics state is off device")
        with wp.ScopedCapture() as cap:
            one(wd)
        steps = c["steps"]
        wp.synchronize_device(monitor.dev)
        perf["setup_s"] = time.perf_counter()-setup
        with monitor.measure(perf):
            for i in range(steps):
                wp.capture_launch(cap.graph)
                if (i+1)%50==0:
                    wp.synchronize_device(monitor.dev)
                    monitor.check()
        final = wd.flexvert_xpos.numpy()
        times = wd.time.numpy()
        return perf,final,times,high.numpy()
    finally:
        monitor.close()


def evaluate(c,initial,final,times,high):
    events=[]
    if high[2] or not np.isfinite(final).all() or not np.isfinite(high).all():
        events.append("solver")
        final = np.nan_to_num(final,nan=0.,posinf=0.,neginf=0.)
    if high[5]:
        events.append("warning")
    if high[0]>.003:
        events.append("shift")
    if high[1]>.25:
        events.append("strain")
    if not np.allclose(times,c["steps"]*c["dt"],atol=c["dt"]*.01,rtol=0):
        events.append("step_count")
    if not np.any(abs(final-initial)>1.e-7):
        events.append("static")
    delta = (final.astype(float)-initial)*1000
    if np.max(abs(delta)) > 1e6:
        events.append("escape")
        delta=np.clip(delta,-1e6,1e6)
    lead = delta[:,:c["mesh"][1]]
    spread=np.max(np.linalg.norm(delta-delta[:1],axis=2))
    if spread>1:
        events.append("repeatability")
    metrics = dict(steps=c["steps"],worlds=len(times),
                   elapsed_sim_s=float(times[0]) if np.isfinite(times[0]) else 0.,
                   displacement_mm=high[0]*1000,strain=high[1],warning=int(high[5]),
                   peak_constraints=int(high[3]), peak_contacts_total=int(high[4]),
                   lead_drop_mm=-np.min(lead[:,:,2]),
                   lead_xy_mm=np.max(np.linalg.norm(lead[:,:,:2],axis=2)),
                   spread_mm=spread, endpoint_mm=delta[0].round(4).tolist())
    return metrics,events


def solve(c,row,capture=None):
    m,d,xml=start(c)
    row["assets_sha256"] = digest(xml.encode())
    initial = d.flexvert_xpos.copy()
    fn = {"warp":parallel,"cpu":cpu}[c["engine"]]
    if c["engine"]=="cpu" and c["worlds"]!=1:
        raise ValueError("Single CPU world required")
    perf,final,times,high = fn(c,m,d)
    metrics,events = evaluate(c,initial,final,times,high)
    metrics["dofs"] = m.nv
    perf["world_steps_s"] = c["steps"]*c["worlds"]/perf["wall_s"]
    perf["sim_s_per_s"] = perf["world_steps_s"]*c["dt"]
    row.update(events=events,metrics=metrics,performance=perf,
               cause="simulation" if events else "none",outcome="fail" if events else "pass")
