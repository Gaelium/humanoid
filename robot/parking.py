"""Stability of an actual free tool with the robot absent. Optional brief external bump."""
import math
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from . import floor,stand
from .ledger import digest


def build(c):
    # Same continuous tool geometry, authority and perturbations as the motion
    # tests. Remove all robot bodies and their channels before the first step.
    _,_,_,source,s=stand.build(c)
    root=ET.fromstring(source)
    world=root.find("worldbody")
    world.remove(world.find("body[@name='base']"))
    for key in ("actuator","sensor","equality"):
        root.remove(root.find(key))
    xml=ET.tostring(root,encoding="unicode")
    m=mj.MjModel.from_xml_string(xml)
    v=mj.MjData(m)
    v.joint("tilt").qpos[0]=s.angle
    mj.mj_forward(m,v)
    return m,v,xml


def solve(c,row,capture=None):
    m,v,xml=build(c)
    row["assets_sha256"]=digest(xml.encode())
    head,pole=v.body("head"),v.body("pole")
    index=m.joint("floating").dofadr[0]
    drag=v.xfrc_applied[head.id]
    push=v.xfrc_applied[pole.id]
    start=head.xpos.copy()
    events={}
    lean=roll=movement=pre=0.
    settled=[]
    pose=[]
    dt=m.opt.timestep
    impulse=np.array(c["impulse"])
    bumped=False
    horizon=c["horizon"]
    for i in range(round(horizon/dt)):
        t=i*dt
        vx,vy=v.qvel[index:index+2]
        x,y,z=head.xpos
        factor=.72+.28*min(1.,max(0.,.5+(x-floor.SEAM)/.08))
        loading=c["resistance"]*factor/math.sqrt(vx*vx+vy*vy+c.get("regularization",.017)**2)
        on=z<floor.NECK+c.get("rise",.004)+.012
        drag[0],drag[1]=(-loading*vx,-loading*vy) if on else (0.,0.)
        drag[5]=-c.get("steering",.12)*math.tanh(v.qvel[index+5]*12) if on else 0.
        if 3.<=t<3.1000001:
            # Half sine, integral exactly the requested impulse in continuous time.
            push[:3]=impulse*math.sin(math.pi*(t-3.)/.1)*(math.pi/.2)
            lever=.90*pole.xmat.reshape(3,3)[:,2]+pole.xpos-pole.xipos
            push[3:]=np.cross(lever,push[:3])
            bumped=True
        elif bumped:
            push[:]=0.
            bumped=False
        mj.mj_step(m,v)
        if i%round(.01/dt):
            continue
        if v.time<t or not np.all(np.isfinite(v.qpos)):
            events["solver"]=t
            break
        angle=math.degrees(math.acos(np.clip(pole.xmat[8],-1.,1.)))
        foot=math.degrees(math.acos(np.clip(head.xmat[8],-1.,1.)))
        shift=np.linalg.norm(head.xpos[:2]-start[:2])
        if t<3.:
            pre=max(pre,angle)
        lean=max(lean,angle)
        roll=max(roll,foot)
        movement=max(movement,shift)
        if angle>12 or foot>5:
            events.setdefault("fall",t)
        if shift>.015:
            events.setdefault("shift",t)
        if i%round(.25/dt)==0:
            pose.append([round(t,2),round(angle,2),round(foot,2)])
        if t>=horizon-.5:
            settled.append(np.linalg.norm(v.qvel))
    if settled and max(settled)>.05:
        events["moving"]=horizon
    row.update(outcome="fail" if events else "pass",events=list(events),event_s=events,
               cause="simulation" if "solver" in events else "mechanical-suspect" if events else "none",
               metrics=dict(shaft_deg=lean,head_deg=roll,before_deg=pre,max_shift_mm=movement*1000,
                            settled_rate=max(settled,default=None),pose=pose))
