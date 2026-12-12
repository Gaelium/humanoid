"""Wet-friction proxies. A real six-DoF plate, open rack and four tine slots."""
import math

import mujoco as mj
import numpy as np

from .machine import Build, DESIGNS, Servo, vec, METAL, GREEN, DARK
from .monitor import Monitor
from .path import Path
from .ledger import digest


def cradle(name, xyz, r, gap=.030, stop=.014):
    x,y,z = xyz
    color = GREEN if name=="tray" else METAL
    geoms = [f'<geom name="{name}" type="box" size=".158 .122 .021" '
             f'pos="{x} {y} {z-.021}" rgba="{color}"/>']
    for dx in [-1,1]:
        for dy in [-1,1]:
            geoms.append(f'<geom name="{name}pin{dx}{dy}" type="capsule" '
              f'pos="{x+.048*dx} {y+dy*(gap/2+.004)} {z+.057}" '
              f'size=".004 .057" rgba="{DARK}"/>')
        # Small end stops beneath the circular rim limit rolling.
        px = math.sqrt(r**2-(r-.011)**2)+stop
        geoms.append(f'<geom name="{name}stop{dx}" type="box" '
             f'pos="{x+dx*px} {y} {z+.0055}" size=".006 .032 .0055" rgba="{DARK}"/>')
    return "".join(geoms)


def saddle(name,center,angle=.18,r=.135,stop=.014):
    """Two inclined bearing faces under the rim. No constraint on the dish."""
    if not 0 < angle < .30:
        raise ValueError("saddle angle outside fixture range")
    x,y,z=center
    parts=cradle(name,center,r,stop=stop).split("/>",1)[1]
    parts+=f'<geom type="box" name="{name}deck" pos="{x} {y} {z-.027}" size=".158 .122 .015" rgba="{GREEN}"/>'
    hw,ht=.050,.006
    a,b=math.cos(angle),math.sin(angle)
    z0=z-r*(1/a-1)
    for sign in [-1,1]:
        # The upper faces meet at (x,z0). Normals point toward the center.
        pos=[x+sign*(hw*a+ht*b),y,z0+hw*b-ht*a]
        parts+=f'<geom type="box" name="{name}v{sign}" pos="{vec(pos)}" euler="0 {-sign*angle} 0" size="{hw} .041 {ht}" rgba="{GREEN}"/>'
    return parts


def trajectory(c):
    r = c["radius"]
    tray = np.array([c.get('tray_x',.399),.242,c.get("tray",.90)])
    rack = np.array([c.get("x",.68),-.090,.31])
    load = c["task"]=="load"
    start, finish = (tray,rack) if load else (rack,tray)
    z = 2*r+c.get("lip",-.031)
    delta = c.get("clearance",.15)
    carry = tray[2]+z+delta
    # Move laterally off the table before dropping below the countertop.
    via = [.456,rack[1],carry]
    upper,lower = tray+[0,0,z],rack+[0,0,z]
    if load:
        points = [upper, upper+[0,0,delta], via, lower+[0,0,.245],lower]
        durations = [1.8,2.25,6.6,3.4]
    else:
        points = [lower,lower+[0,0,.245],via,upper+[0,0,delta],upper]
        durations = [3.4,6.6,2.25,1.8]
    rows = [[0,*(points[0]+[0,0,.08])],[1.,*points[0]],[1.5,*points[0]]]
    for dt,p in zip(durations,points[1:]):
        rows.append([rows[-1][0]+dt,*p])
    release = rows[-1][0]+.15
    rows.extend([[release+.50,*points[-1]],
                 [release+1.82,*(points[-1]+[0,0,.112])],
                 [release+2.2,*(points[-1]+[0,0,.112])]])
    return Path(rows),release,start,finish,tray,rack


def build(c):
    r = c["radius"]
    path,release,start,finish,tray,rack = trajectory(c)
    b = Build(DESIGNS[c["design"]],c.get("dt",.001),c.get("contact",.005))
    b.base([(-1,[*path.at(0)[0],0,0,0])],.059)
    b.equalities.append('<joint joint1="bl" joint2="br" polycoef="0 1 0 0 0" solref=".003 1" solimp=".94 .99 .001"/>')
    fixture = c.get("fixture",r)
    b.bodies.append(cradle("tray",tray,fixture,c.get("gap",.03),c.get("stop",.014)))
    b.bodies.append(cradle("rack",rack,fixture,c.get("gap",.03),c.get("stop",.014)))
    if c.get("multi"):
        b.flags = '<flag multiccd="enable"/>'
    shape = f'type="cylinder" size="{r} {c["thickness"]/2}"'
    if c.get("shape")=="mesh":
        points = [[r*math.cos(a),r*math.sin(a),c["thickness"]*s/2]
                  for a in np.linspace(0,2*math.pi,48,endpoint=False) for s in [-1,1]]
        b.assets = f'<mesh name="disc" vertex="{vec(np.ravel(points))}"/>'
        shape = 'type="mesh" mesh="disc"'
    b.bodies.append(f"""
      <geom name="cabinet" type="box" size=".138 .114 {(tray[2]-.044)/2}" pos="{tray[0]+.018} {tray[1]+.01} {(tray[2]-.044)/2}" rgba=".39 .47 .53 1"/>
      <geom name="door" type="box" size=".297 .247 .021" pos=".601 -.165 .205" rgba=".39 .47 .53 1"/>
      <geom name="rails" type="box" size=".24 .202 .02" pos=".638 -.165 .254" rgba=".38 .58 .63 1"/>
      <body name="dish" pos="{vec(start+[c.get('dx',0),c.get('dy',0),r+.00025])}">
        <freejoint name="plate"/>
        <geom name="ceramic" {shape} euler="1.5707963268 0 0"
          mass="{c['mass']}" priority="3" condim="4" friction="{c['mu']} .002 .0001" rgba=".94 .73 .4 1"/>
      </body>""")
    m,v,xml = b.create()
    return b,m,v,xml,path,release,start,finish


def solve(c,row,capture=None):
    b,m,v,xml,path,release,start,finish = build(c)
    row["assets_sha256"] = digest(xml.encode())
    servo = Servo(b,m,v)
    mon = Monitor(b,m,v,servo)
    plate = v.body("dish")
    tcp = v.site("btcp").xpos
    object_id = m.geom("ceramic").id
    dest = m.geom("rack" if c["task"]=="load" else "tray").id
    allowed = {(p,object_id) for p in mon.pad}
    radius = c["radius"]
    initial = plate.xpos.copy()
    initial_grasp = None
    grasped = released = False
    max_lift = slip = impact = tilt_peak = omega = penetration = 0.
    frames = 0
    sample = round(.005/b.dt)
    target = finish+[0,0,radius]
    close = 1.05
    vertical_end = 3.3 if c["task"]=="load" else 4.9
    across_end = release-.15-(3.4 if c["task"]=="load" else 1.8)
    transit_min = float("inf")
    lift_end = float("inf")
    contact_reaction = []
    wrench = np.zeros(6)
    seated = True
    contacts = 0
    landed = False
    steps = round(path.duration/b.dt)
    for i in range(steps):
        t = i*b.dt
        if t+1e-7 >= servo.next:
            xyz = path.at(t)[0]
            if t<close or t>=release:
                drive = np.clip(1200*(.0295-v.qpos[servo.gap_q]),-10.,10.)
            else:
                drive = -min(1.,.2+(t-close)/.2)*c.get("squeeze",b.d.squeeze)
            servo.drive([[*xyz,0,0,0]],close=drive)
        incoming = abs(v.joint("plate").qvel[2])
        mj.mj_step(m,v)
        if not landed and abs(plate.xpos[2]-target[2])<.012 and abs(plate.xpos[0]-target[0])<.15:
            if any({int(a),int(b1)}=={dest,object_id} for a,b1 in v.contact.geom):
                impact = incoming
                landed = True
        if i%sample:
            continue
        if v.time<t:
            row.update(outcome="fail",metrics={"instability_s":t},events=["solver"],cause="simulation")
            return
        pairs = mon.sample(t,sample*b.dt,allowed)
        held = {x for x,y in pairs if y==object_id and x in mon.pad}
        on_target = any({x,y}=={object_id,dest} for x,y in pairs)
        normal = plate.xmat.reshape(3,3)[:,1]
        tilt = math.degrees(math.acos(min(1,abs(normal[1]))))
        velocity = abs(v.joint("plate").qvel[2])
        relative = plate.xmat.reshape(3,3).T@(tcp-plate.xpos)
        if 1.4<t<=1.5:
            initial_grasp = relative.copy()
            grasped |= len(held)==2
        max_lift = max(max_lift,plate.xpos[2]-initial[2])
        rise = plate.xpos[2]-initial[2]
        if vertical_end-.1 <= t < vertical_end:
            lift_end = min(lift_end,rise)
        if vertical_end <= t < across_end:
            touching = any((x==object_id and y not in mon.pad) or
                           (y==object_id and x not in mon.pad) for x,y in pairs)
            mon.flag("support",touching)
            transit_min = min(transit_min,plate.xpos[2]-radius-min(start[2],finish[2]))
            reaction = {p:0. for p in mon.pad}
            for j,(x,y) in enumerate(pairs):
                if x in mon.pad and y==object_id:
                    mj.mj_contactForce(m,v,j,wrench)
                    reaction[x] += wrench[0]
            contact_reaction.append(min(reaction.values()))
        if 1.5<t<release:
            shift = np.linalg.norm(relative-initial_grasp)
            slip = max(slip,shift)
            tilt_peak = max(tilt_peak,tilt)
            mon.flag("grip",len(held)<2,.05)
            mon.flag("slip",shift>.010)
            mon.flag("drop",plate.xpos[2]<min(start[2],finish[2])+radius-.012)
            contacts += int(len(held)==2)
            omega = max(omega,np.linalg.norm(v.joint("plate").qvel[3:]))
            if len(held)==2:
                penetration = max(penetration,c["thickness"]-sum(v.qpos[servo.gap_q]))
        else:
            shift = 0.
        if on_target:
            if not landed:
                impact = max(impact,velocity)
            landed = True
        if t>release+1.8:
            released = len(held)==0
        if t >= path.duration-.25:
            seated &= on_target and not held and tilt<=6 and not np.any(abs(plate.xpos-target)>[.015,.008,.006])
        if capture and t+1e-6 >= frames/capture.fps:
            from .film import camera
            cams = [camera((.425,.06,.71),2.32,147,-19),camera(plate.xpos+[0,0,.07],.59,130,-16)]
            phase = "Approach" if t<close else "Pinch" if t<1.5 else "Carry" if t<release else "Release" if t<release+.5 else "Retreat"
            capture.frame(m,v,t,dict(slip_mm=shift*1000, height=plate.xpos[2]*1000,
                         tilt_deg=tilt,contacts=len(held), x=plate.xpos[0], y=plate.xpos[1]),
                         cams,[("Grip drift","slip_mm","mm",10),("Height","height","mm",None),
                         ("Tilt","tilt_deg","deg",6),("Pads touching","contacts","",None)],phase)
            frames+=1
    delta = abs(plate.xpos-target)
    separation = np.linalg.norm(tcp-plate.xpos)-radius
    for name,flag in (("acquire",not grasped),("lift",lift_end<.13),("seated",not seated),("placement",not on_target or
             np.any(delta>[.015,.008,.006]) or tilt>6),
             ("release",not released or separation<.08),("impact",impact>.12)):
        mon.flag(name,flag)
    reserve = 2*min(b.d.squeeze,c.get("squeeze",b.d.squeeze))*c["mu"]/(9.81*c["mass"])
    mon.finish(row,dict(static_grip_ratio=reserve,retained=seated,
                  reaction_p05_N=np.percentile(contact_reaction,5),lift_end_mm=lift_end*1000,
                  transit_z_mm=transit_min*1000,omega=omega,gap_loss_mm=penetration*1000,grasp=grasped,lift_mm=max_lift*1000,slip_mm=slip*1000,tilt_deg=tilt,
                  max_tilt_deg=tilt_peak,error_xyz_mm=delta*1000,impact_mps=impact,
                  placed=on_target,released=released,separation_mm=separation*1000,
                  carry_contact=contacts*sample*b.dt/(release-1.5),steps=steps))
