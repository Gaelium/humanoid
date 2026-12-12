"""Loss of motive effort on the articulated plant. No hardware interface."""
import math

import mujoco as mj
import numpy as np

from .ledger import digest
from .machine import Build, DESIGNS, Servo
from .monitor import Monitor

CUT = 1.6


def ramp(t):
    """Smoothstep to full speed over 0.8 s, and its analytic integral."""
    a = min(t/.8,1.)
    return 3*a*a-2*a**3, .8*(a**3-.5*a**4)+max(0.,t-.8)


def solve(c,row,capture=None):
    d=DESIGNS[c["design"]]
    b=Build(d,c.get("dt",.001))
    cruise = c.get("speed",.30)
    descent = c.get("descent",0.)
    def hands(x,fall):
        return [[.42+x,y,z-fall,0.,0.,0.] for y,z in [(.178,1.02),(-.178,.73)]]
    b.base(list(zip([1,-1],hands(0,0))),.012,tire=c.get("tire",.68))
    m,v,xml=b.create()
    row["assets_sha256"]=digest(xml.encode())
    servo=Servo(b,m,v)
    mon=Monitor(b,m,v,servo)
    sample=round(.005/b.dt)
    delay = c.get("brake_ms",30)*.001
    soft = c["task"]=="linkstop"
    off = CUT+(.14 if soft else 0)
    ordered = soft and c.get("ordered",False)
    brake_at = (CUT+.06 if ordered else off)+delay
    liftq, liftdof = servo.q[::6],servo.dof[::6]
    engaged = disabled = False
    per_axis = np.zeros(6)
    per_limit = np.zeros(6)
    speed_at = drop = translation = yaw_max = shift = end_speed = rest_after = 0.
    datum = None
    for i in range(round((CUT+2.)/b.dt)+1):
        t = i*b.dt
        if t+1e-7>=off and not disabled:
            # Zero both position gains and velocity biases on all drives.
            m.actuator_gainprm[:]=0
            m.actuator_biasprm[:]=0
            v.ctrl[:]=0
            disabled=True
        if t+1e-7>=brake_at and not engaged:
            m.dof_frictionloss[servo.wvel]=[c["wheel"],0. if c.get("single") else c["wheel"]]
            m.dof_frictionloss[liftdof]=np.maximum(m.dof_frictionloss[liftdof],c["brake"])
            if c.get("firm"):
                at = np.r_[servo.wvel,liftdof]
                m.dof_solref[at,:] = [.003,1.]
                m.dof_solimp[at,:3] = [.995,.999,.0001]
            if c.get("wrist"):
                at = servo.dof[4::6]
                m.dof_frictionloss[at]=c["wrist"]
                m.dof_solref[at,:] = [.003,1.]
                m.dof_solimp[at,:3] = [.995,.999,.0001]
            engaged=True
        if t+1e-7>=servo.next and not disabled:
            fraction,dist=ramp(t)
            if ordered and t>=CUT+.06:
                dt=t-CUT-.06
                fraction=max(0.,1.-dt/.08)
                dist=ramp(CUT+.06)[1]+dt-dt*dt/.16
            x=cruise*dist
            servo.drive(hands(x,descent*dist),x,cruise*fraction,close=0.)
            if t>=CUT+.06:
                # Local command velocity ramp, no extrapolation of the last packet.
                speed=cruise*max(0.,1.-(t-CUT-.06)/.08)
                v.ctrl[servo.wheel]=speed/d.wheel_radius
        if i==round(CUT/b.dt):
            datum=v.qpos.copy()
            speed_at=np.linalg.norm(v.qvel[:2])
            fall_at=-np.mean(v.qvel[liftdof])
        if c.get("load"):
            v.qfrc_applied[:]=0.
            for tag in "ab":
                mj.mj_applyFT(m,v,np.array([0.,0.,-9.81*c["load"]]),np.zeros(3),
                               v.site(tag+"tcp").xpos,m.body(tag+"wrist").id,v.qfrc_applied)
        mj.mj_step(m,v)
        if i%sample:
            continue
        mon.sample(t,sample*b.dt,set())
        if datum is None:
            continue
        drop=max(drop,float(max(datum[liftq]-v.qpos[liftq])))
        translation=max(translation,float(np.linalg.norm(v.qpos[:2]-datum[:2])))
        yaw_max=max(yaw_max,abs(math.degrees(2*math.atan2(v.qpos[6],v.qpos[3]))))
        q=v.qpos[servo.q]
        per_axis=np.maximum(per_axis,abs((q-datum[servo.q]).reshape(-1,6)).max(axis=0))
        per_limit=np.maximum(per_limit,np.maximum(servo.qmin-q,q-servo.qmax).reshape(-1,6).max(axis=0))
        shift=max(shift,max(per_axis[1:]))
        end_speed=max(float(np.linalg.norm(v.qvel[:2])),float(max(abs(v.qvel[liftdof]))))
        if end_speed>.005:
            rest_after=t-CUT
        mon.flag("runout",translation>.100)
        mon.flag("fall",drop>.015)
        mon.flag("yaw",yaw_max>5)
    mon.flag("still_moving",end_speed>.005)
    if c.get("swing"):
        mon.flag("swing",shift>math.radians(15))
    mon.flag("entry",(cruise>0 and speed_at<cruise*.9) or (descent>0 and fall_at<descent*.9))
    mon.finish(row,dict(peak_delta_si=per_axis,stop_by_axis_si=per_limit,entry_mps=speed_at,descent_mps=fall_at,
                 drop_mm=drop*1000,travel_mm=translation*1000,heading_deg=yaw_max,
                 excursion_deg=math.degrees(shift),last_motion_s=rest_after,
                 final_mps=end_speed,passive_delay_ms=delay*1000))
