"""Hinged door with spring, passive latch and independently sliding lower rack."""
import math

import mujoco as mj
import numpy as np

from .machine import Build,DESIGNS,Servo,vec,DARK,METAL,GREEN
from .ledger import digest
from .monitor import Monitor
from .path import Path

HINGE = np.array([.876,-.165,.205])
RACK = np.array([1.15,-.165,.310])
STROKE = .51
SWING = math.pi/2
BASE = .05


def knob(c):
    if c.get("extension"):
        return np.array([-.044,-.339,.550])
    return np.array([-.075,0,.534])


def door_point(angle,offset):
    a,b=math.cos(angle),math.sin(angle)
    x,y,z=offset
    return HINGE+[x*a-z*b,y,x*b+z*a]


def fixture(b,c,angle,slide,insert=""):
    b.start.update(panel=angle,basket=slide)
    e=""
    if c.get("extension"):
        e=f"""
            <geom name="bracket" type="box" pos="-.023 -.239 .55" size=".022 .012 .021"
                  mass=".045" rgba="{GREEN}"/>
            <body name="shaft" pos="-.044 -.339 .550">
              <joint type="hinge" axis="0 1 0" damping=".002" frictionloss=".006"/>
              <geom name="sleeve" type="capsule" fromto="0 .089 0 0 -.080 0"
                size=".014" friction=".90 .002 .0001" mass=".094" rgba=".98 .65 .17 1"/>
            </body>"""
    b.bodies.append(f"""
      <geom name="back" type="box" size=".025 .258 .397" pos="1.44 -.165 .397" rgba=".34 .4 .45 1"/>
      <geom name="upper" type="box" size=".253 .256 .021" pos="1.162 -.165 .806" rgba=".40 .55 .63 1"/>
      <geom name="pedestal" type="box" size=".245 .236 .109" pos="1.16 -.165 .109" rgba=".33 .43 .52 1"/>
      <body name="panel" pos="{vec(HINGE)}">
        <joint name="panel" type="hinge" axis="0 -1 0" range="0 {SWING}"
          stiffness="{c.get('spring',10.)}" damping="{c.get('damping',2.2)}"
          frictionloss="{c.get('hinge_drag',.65)}" solreflimit=".006 1"/>
        <geom name="door" type="box" size=".021 .247 .289" pos="0 0 .289"
          mass="{c.get('panel_kg',6.)}" rgba=".32 .48 .55 1"/>
        <geom name="pull" type="capsule" fromto="-.075 -.135 .534 -.075 .135 .534"
              size=".014" friction=".85 .003 .0001" mass=".11" rgba="{METAL}"/>
        <geom name="fastener1" type="capsule" size=".011" fromto="-.075 -.125 .534 0 -.125 .534" mass=".028" rgba="{DARK}"/>
        <geom name="fastener2" type="capsule" size=".011" fromto="-.075 .125 .534 0 .125 .534" mass=".028" rgba="{DARK}"/>
        {e}
      </body>
      <body name="rack" pos="{vec(RACK)}">
        <joint name="basket" type="slide" axis="-1 0 0" range="0 {STROKE}"
            frictionloss="{c.get('drag',8.)}" damping="4" solreflimit=".006 1"/>
        <geom name="rack" type="box" size=".226 .217 .020" pos="0 0 -.020"
            mass="{c.get('rack_kg',4.)}" rgba="{METAL}"/>
        <geom name="bar" type="capsule" fromto="-.226 -.135 .084 -.226 .135 .084"
            size=".013" mass=".11" rgba="{GREEN}" friction=".92 .003 .0001"/>
        <geom name="rod1" type="capsule" fromto="-.226 -.123 0 -.226 -.123 .084"
            size=".007" mass=".02" rgba="{DARK}"/>
        <geom name="rod2" type="capsule" fromto="-.226 .123 0 -.226 .123 .084"
            size=".007" mass=".02" rgba="{DARK}"/>
        {insert}
      </body>""")


def latch(v,force):
    # Restoring torque from a short-range detent. Its position integral is potential energy.
    value = v.joint("panel").qpos[0]
    v.joint("panel").qfrc_applied[0] = -.55*force*max(0.,1.-max(0.,value)/.04)**2


def target(c,q,distance=0.):
    if c["task"].startswith("door"):
        xyz=door_point(q,knob(c))
        pitch=c.get("angle",1.10)*q/SWING
    else:
        xyz=RACK+[-.226-q,0,.084]
        pitch=0.
    axis=np.array([math.cos(pitch),0,-math.sin(pitch)])
    return np.array([*(xyz-distance*axis),0,pitch,math.pi/2])


def trajectory(c):
    door=c["task"].startswith("door")
    reverse=c["task"] in ("doorclose","rackin")
    begin,end=0.,SWING if door else STROKE
    if reverse:
        begin,end=end,begin
    duration=(12.0 if door else 5.0)*c.get("tempo",1.)
    stop=1.60+duration
    release=stop+.30
    requested=end+(c.get("extra",0.) if c["task"]=="rackout" else 0.)
    path=Path([[0,begin,.078],[1.,begin,0.],[1.6,begin,0.],[stop,requested,0.],
               [release+.4,requested,0.],[release+1.5,requested,.082],[release+2.0,requested,.082]])
    return path,begin,end,release


def build(c):
    path,begin,end,release=trajectory(c)
    door=c["task"].startswith("door")
    b=Build(DESIGNS[c["design"]],c.get("dt",.001),c.get("contact",.005))
    b.flags='<flag multiccd="enable"/>'
    start=target(c,*path.at(0)[0])
    start[0]-=BASE
    b.base([(-1,start)],.064)
    b.equalities.append('<joint joint1="bl" joint2="br" polycoef="0 1 0 0 0" solref=".003 1" solimp=".94 .99 .001"/>')
    fixture(b,c,begin if door else SWING,0 if door else begin)
    m,v,xml=b.create()
    v.qpos[0]=BASE
    mj.mj_forward(m,v)
    return b,m,v,xml,path,end,release


def solve(c,row,capture=None):
    b,m,v,xml,path,end,release=build(c)
    row["assets_sha256"]=digest(xml.encode())
    servo=Servo(b,m,v)
    mon=Monitor(b,m,v,servo)
    door=c["task"].startswith("door")
    knob_name=("sleeve" if c.get("extension") else "pull") if door else "bar"
    rail=m.geom(knob_name).id
    allowed={(p,rail) for p in mon.pad}
    joint=v.joint("panel" if door else "basket")
    tcp=v.site("btcp").xpos
    sample=round(.005/b.dt)
    peak=drift=0.
    grasp=False
    held_time=frames=samples=0
    close=1.05
    # A colliding reset is an infeasible plan. Do not inject energy at start.
    for a,g in v.contact.geom:
        if a!=mon.floor and (a in mon.robot or g in mon.robot):
            row.update(outcome="fail",events=["initial_collision"],event_s=dict(initial_collision=0.),
                       cause="reference",metrics=dict(interference=[m.geom(a).name,m.geom(g).name],
                       penetration_mm=-1000*min(v.contact.dist)))
            return
    for i in range(round(path.duration/b.dt)):
        t=i*b.dt
        if t+1e-7>=servo.next:
            pose=target(c,*path.at(t)[0])
            if t<close or t>=release:
                drive=np.clip(1200*(.032-v.qpos[servo.gap_q]),-12.,12.)
            else:
                drive=-min(1.,.15+(t-close)/.22)*c.get("squeeze",b.d.squeeze)
            servo.drive([pose],BASE,close=drive)
        latch(v,c.get("latch",12.))
        mj.mj_step(m,v)
        peak=max(peak,abs(joint.qvel[0]))
        if i%sample:
            continue
        if v.time<t:
            row.update(outcome="fail",metrics={"instability_s":t},events=["solver"],cause="simulation")
            return
        pairs=mon.sample(t,sample*b.dt,allowed)
        held={a for a,g in pairs if a in mon.pad and g==rail}
        error=np.linalg.norm(tcp-target(c,joint.qpos[0])[:3])
        if 1.44<t<=1.6:
            grasp |= len(held)==2
        if 1.6<t<release:
            held_time+=int(len(held)==2)
            samples+=1
            mon.flag("grip",len(held)!=2,.08)
            mon.flag("drift",error>.015)
            drift=max(drift,error)
        if capture and t+1e-6>=frames/capture.fps:
            from .film import camera
            cams=[camera((.47,-.19,.59),2.19,50,-22),camera(tcp,.53,107,-17)]
            phase="Approach" if t<close else "Grip" if t<1.6 else "Move" if t<release else "Release" if t<release+.45 else "Retreat"
            capture.frame(m,v,t,dict(door=math.degrees(v.joint("panel").qpos[0]),
                         rack=1000*v.joint("basket").qpos[0],wrist=np.linalg.norm(mon.moments[0]),pads=len(held)),
                         cams,[("Door angle","door","deg",None),("Rack travel","rack","mm",None),
                               ("Wrist","wrist","N m",None),("Pads touching","pads","",None)],phase)
            frames+=1
    final=abs(joint.qpos[0]-end)
    tolerance=(math.radians(3 if end else 1) if door else .008)
    for name,flag in [("acquire",not grasp),("end",final>tolerance),
                ("release",bool(held) or error<.060),("impact",peak>(.5 if door else .25)),
                ("settle",abs(joint.qvel[0])>(.10 if door else .02))]:
        mon.flag(name,flag)
    mon.finish(row,dict(position=joint.qpos[0],target=end,error=final,grasped=grasp,peak_rate=peak,
           held_fraction=held_time/max(1,samples),
           drift_mm=drift*1000,separation_mm=error*1000,angle_deg=math.degrees(v.joint("panel").qpos[0]),
           basket_mm=1000*v.joint("basket").qpos[0],duration_s=path.duration))
