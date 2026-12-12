"""Opposite-direction reference test with a prescribed external test wrench."""
import mujoco as mj
import numpy as np

from .machine import Build, DESIGNS, Servo, chassis_metrics
from .path import Path
from .ledger import digest


def solve(c,row,capture=None):
    b = Build(DESIGNS[c["design"]])
    pose = np.array([c.get("reach",.69), .145, .52, 0.,0.,0.])
    b.base([(1,pose)],.008)
    m,v,xml = b.create()
    servo = Servo(b,m,v)
    row["assets_sha256"] = digest(xml.encode())
    rng = np.random.default_rng(c["seed"])
    tcp = v.site("atcp").xpos
    wrist = m.body("awrist").id
    fixture = v.xfrc_applied[wrist]
    home = rng.uniform(-1,1,6)*np.array([.00025]+[.00075]*5)
    load = c["mass"]*9.81
    time, end = 0., []
    slip, margin, bias = 0., 1., np.zeros(6)
    settle = drift = peak = 0.
    path = Path([[0,0],[.65,1],[1.3,0],[2.2,0]])
    count = c.get("cycles",20)
    stress = c.get("stress", False)
    feedback = c.get("center", False)
    smooth = c.get("smooth", False)
    correction = np.zeros(3)
    max_correction = 0.
    missed = 0
    for trial in range(count):
        lag = 2 if stress else 1
        delay = []
        desired = np.zeros(3)
        if not smooth:
            correction = np.zeros(3)
        sample_time = 1.10 if smooth else 1.30
        direction = 1 if trial%2==0 else -1
        window = []
        for i in range(2200):
            t = i*b.dt
            y, _ = path.at(t)
            request = pose.copy()
            request[1] += direction*.06*y[0]
            if feedback and t>=sample_time:
                sample_time += 1/30
                observation = tcp + rng.normal(0,.0007 if stress else .00035,3)
                sample = np.round(observation/.0005)*.0005
                if stress and rng.random()<.10:
                    sample = None
                    missed += 1
                if smooth and sample is not None:
                    sample = request[:3]+correction-sample
                delay.append(sample)
                if len(delay)>lag:
                    measurement = delay.pop(0)
                    if smooth and measurement is not None and t < 1.66:
                        desired = np.clip(.70*desired+.30*measurement,-.018,.018)
                    elif not smooth and measurement is not None and t < 1.96:
                        correction = np.clip(correction+.26*(pose[:3]-measurement),-.018,.018)
            if smooth:
                correction += np.clip(desired-correction,-.00006,.00006)
            max_correction = max(max_correction,np.linalg.norm(correction))
            request[:3] += correction
            force = np.array([0.,direction*(6 if load else 0),-load])
            fixture[:3] = force
            fixture[3:] = np.cross(tcp-v.xipos[wrist], force)
            if time+1e-7>=servo.next:
                if c.get("compensated"):
                    # Load estimate from a scale and calibrated fixture, not future errors.
                    jac = np.zeros((3,m.nv))
                    mj.mj_jacSite(m,v,jac,None,m.site("atcp").id)
                    bias = -.85*jac[:,servo.dof].T@force
                servo.drive([request],errors=home,feed=bias)
            mj.mj_step(m,v)
            time += b.dt
            if i%5 == 0:
                servo.sense()
                if t >= 1.30:
                    window.append(tcp.copy())
                margin_now, slip_now = chassis_metrics(v,servo)
                margin = min(margin,margin_now)
                slip += .005*slip_now
                peak = max(peak,np.linalg.norm(tcp-request[:3]+correction))
        sample = np.array(window)
        final = sample[-20:].mean(axis=0)
        end.append(final)
        outside = np.flatnonzero(np.linalg.norm(sample-final,axis=1)>.0012)
        settle = max(settle,.005*(outside[-1]+1) if len(outside) else 0.)
        drift = max(drift,np.linalg.norm(sample[-60]-final))
    end = np.array(end)
    gap = np.linalg.norm(end[::2].mean(axis=0)-end[1::2].mean(axis=0))
    error = np.linalg.norm(end-pose[:3],axis=1)
    metrics = servo.metrics()
    metrics.update(missed=missed,correction_mm=max_correction*1000,reversals=count,opposed_mm=gap*1000,error_mm=error.max()*1000,
            error_mean_mm=error.mean()*1000,track_mm=peak*1000,settle_s=settle,
            drift_mm=drift*1000,tip_mm=margin*1000,wheel_slip_mm=slip*1000,
            home_error=home,endpoints_mm=(end-pose[:3])*1000)
    criteria = dict(accuracy=error.max()>.008,spread=gap>.004,settle=settle>.5,
                    drift=drift>.001,duty=metrics["duty_ratio"]>1,reach=metrics["reach_min_mm"]<0,
                    speed=metrics["reference_speed_ratio"]>1)
    events = [k for k,bad in criteria.items() if bad]
    row.update(metrics=metrics,events=events,outcome="fail" if events else "pass",
               cause="execution-suspect" if events else "none")
