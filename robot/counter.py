"""Free scrubbing implement, distributed compliant pad and movable spill proxy."""
import math
import zlib
from collections import deque

import mujoco as mj
import numpy as np
from .bridge import standby

from .ledger import digest
from . import depth as imaging,register,instruments
from .machine import Build, DESIGNS, Servo, vec, GREEN, DARK
from .monitor import Monitor
from .path import Path

HOME = .093
TOP = .9
PAD = np.array([.075,.054])
NEAR = .29
ORIGIN = .02
WIDTH = .32
CELL = .005
STOW = [.189,-.200,.655,0.,-1.32,0.]


def implement(c, position):
    tiles = []
    dx = c.get("offset",.06)
    height = c.get("height",HOME)
    center = (height+.059+.034)/2
    for i in range(9):
        x,y = (i//3-1)*.05,(i%3-1)*.036
        tiles.append(f"""
        <body name="shoe{i}" pos="{x} {y} .006">
          <joint name="spring{i}" type="slide" axis="0 0 1"
            range="-.001 .012" damping="1.8" stiffness="{c.get('spring',350)}"/>
          <geom name="tile{i}" type="box" size=".0248 .0178 .006" mass=".006"
            priority="4" friction="{c['drag']} .002 .0001" rgba="{GREEN}"/>
        </body>""")
    return f"""
      <body name="cleaner" pos="{vec(position)}">
        <freejoint name="freepad"/>
        <geom name="backing" type="box" pos="0 0 .029" size=".075 .054 .005"
          mass=".071" rgba="{DARK}"/>
        <geom name="grip" type="box" pos="{-dx} 0 {center}" size=".021 .016 {center-.034}"
          mass=".095" rgba=".95 .76 .25 1" condim="4" friction=".95 .004 .0001"/>
        {''.join(tiles)}
      </body>"""


def pattern(c):
    inset = c.get("inset",.065)
    x = NEAR+inset
    back = NEAR+c.get("depth",.61)-inset
    ys = np.linspace(ORIGIN+.048,ORIGIN+WIDTH-.048,4)
    if c.get("route")=="detour":
        cx,cy = c["cup"]
        y0,y1,y2,y3 = ys[0],.139,cy-c.get("passby",.125),ys[-1]
        left,right = cx-c.get("left",.116),cx+c.get("right",.222)
        return np.array([[x,y0],[back,y0],[back,y1],[x,y1],[x,y2],[back,y2],
                         [back,y3],[right,y3],[right,y2],[x,y2],[x,y3],[left,y3],
                         [left,y2],[x,y2],[x,y0]])
    xy = []
    for i,y in enumerate(ys):
        if i:
            xy.append([xy[-1][0],y])
        else:
            xy.append([x,y])
        xy.append([x if i%2 else back,y])
    xy.append(xy[0])
    return np.array(xy)


def trajectory(c):
    xy = pattern(c)
    first = xy[0].copy()
    delta = c.get("reference_shift",[0.,0.])
    xy[0] += delta
    xy[-1] += delta
    dx = c.get("offset",.06)
    home = np.array([*xy[0],TOP+c.get("height",HOME)+c.get("reference_z",0.)])-[dx,0,0]
    target = c.get("target",10.)
    comp = target/(9*350)
    rows = [[0,*(home+[0,0,.08])],[1.,*home],[1.55,*home],[2.25,*(home-[0,0,comp])]]
    if c.get("instrument"):
        rows[0]=[0,first[0]-dx,first[1],TOP+c.get("height",HOME)+.080]
    wait=c.get('jaw_wait',0.)
    start = 2.75
    rows.append([start,*rows[-1][1:]])
    for a,b in zip(xy,xy[1:]):
        dt = (3.65 if a[0]!=b[0] else (2.15 if abs(a[1]-b[1])>.15 else 1.25))*c.get("tempo",1.)
        rows.append([rows[-1][0]+dt,b[0]-dx,b[1],home[2]-comp])
    finish = rows[-1][0]
    release = finish+.8
    rows.extend([[release,*home],[release+.5,*home],[release+1.9,*(home+[0,0,.11])],
                 [release+2.25,*(home+[0,0,.11])]])
    delay=c.get("approach",1.)-1.
    for values in rows[1:]:
        values[0]+=delay
    for values in rows[2:]:
        values[0]+=wait
    for values in rows[-3:]:
        values[0]+=wait
    return Path(rows),start+delay+wait,finish+delay+wait,release+delay+wait


def build(c):
    b = Build(DESIGNS[c["design"]],c.get("dt",.001),c.get("contact",.005))
    path,start,finish,release = trajectory(c)
    if c.get("variation"):
        b.sample=c["seed"]
    aims=[(1,[*path.at(0)[0],0,0,0])]
    if c.get("both"):
        aims.append((-1,standby(c,STOW)))
        b.equalities.append('<joint joint1="bl" joint2="br" polycoef="0 1 0 0 0" solref=".003 1" solimp=".94 .99 .001"/>')
    b.configure_pad(c)
    b.base(aims,.064)
    b.equalities.append('<joint joint1="al" joint2="ar" polycoef="0 1 0 0 0" solref=".003 1" solimp=".94 .99 .001"/>')
    b.flags = '<flag multiccd="enable"/>'
    z = TOP+c.get("dz",0.)
    plate = [*(pattern(c)[0]+c.get("post_shift",[0.,0.])),z+.0001]
    cup = [*c.get("cup",[.54,.415]),z+.0551]
    depth = c.get("depth",.61)
    b.bodies += [f"""
      <geom name="surface" type="box" pos="{NEAR+depth/2} .20 {z-.025}"
        size="{depth/2} .305 .025" rgba=".81 .80 .74 1"/>
      <geom name="bench" type="box" pos="{NEAR+depth/2} .20 {(z-.05)/2}"
        size="{depth/2-.02} .282 {(z-.05)/2}" rgba=".42 .51 .57 1"/>
      <body name="vessel" pos="{vec(cup)}">
        <freejoint name="mug"/>
        <geom name="cup" type="cylinder" size=".034 .055" mass=".35" rgba=".8 .29 .21 1"/>
        <geom name="fill" type="cylinder" size=".030 .001" mass="0"
          contype="0" conaffinity="0" pos="0 0 .055" rgba=".36 .73 .85 1"/>
      </body>""",implement(c,plate)]
    if c.get("block"):
        b.bodies.append(f'<geom name="clutter" pos=".525 .159 {z+.04}" type="box" size=".021 .031 .040"/>')
    m,v,xml = b.create()
    return b,m,v,xml,path,start,finish,release


class Area:
    """Travel per 5 mm worktop cell under loaded pad sections."""
    def __init__(self,depth):
        x,y = np.meshgrid((np.arange(round(depth/CELL))+.5)*CELL,
                          (np.arange(round(WIDTH/CELL))+.5)*CELL)
        edge_x,edge_y = np.minimum(x,depth-x),np.minimum(y,WIDTH-y)
        self.x,self.y = x+NEAR,y+ORIGIN
        self.edge = (edge_x<.02)|(edge_y<.02)
        self.corners = [(a<.03)&(b<.03) for a in (x,depth-x) for b in (y,WIDTH-y)]
        self.travel = np.zeros_like(x)

    def add(self,xy,R,forces,distance):
        if distance<=0:
            return
        cx,cy = (xy-[NEAR,ORIGIN])/CELL
        box = (slice(max(0,int(cy)-21),int(cy)+22),slice(max(0,int(cx)-21),int(cx)+22))
        dx,dy = self.x[box]-xy[0],self.y[box]-xy[1]
        u,v = dx*R[0,0]+dy*R[1,0]+PAD[0], dx*R[0,1]+dy*R[1,1]+PAD[1]
        i = np.floor(u/.05).astype(int)
        j = np.floor(v/.036).astype(int)
        inside = (0<=i)&(i<3)&(0<=j)&(j<3)
        self.travel[box] += distance*(inside & (forces[np.clip(3*i+j,0,8)]>=.2))

    def result(self,cup=None):
        covered = self.travel>=.020
        bits = zlib.compress(np.packbits(covered).tobytes()).hex()
        accessible = np.ones_like(covered) if cup is None else np.hypot(self.x-cup[0],self.y-cup[1])>.05
        return dict(area=np.mean(covered),accessible=np.mean(covered[accessible]),edge=np.mean(covered[self.edge]),
                    corners=[np.mean(covered[mask]) for mask in self.corners],
                    map_shape=covered.shape,map_bits=bits)


class Pressure:
    """Wrist-normal feedback, sampled at 100 Hz. Positive correction moves up."""
    def __init__(self,c):
        self.rng = np.random.default_rng(c["seed"])
        self.target = c.get("target",10.)
        self.gain = c.get("gain",.0025)
        self.error = c.get("sensor_bias",0.)
        self.noise = c.get("sensor_noise",.15)
        self.z = self.force = self.next = 0.
        self.active = c.get("feedback",False)

    def sample(self,t,wrist,tare,active):
        if t+1e-7 >= self.next:
            self.next += .01
            obs = round((tare-wrist+self.error+self.noise*self.rng.standard_normal())*10)/10
            self.force += .28*(obs-self.force)
            if active and self.active:
                speed = min(.012,max(-.012,self.gain*(self.force-self.target)))
                self.z = min(.012,max(-.012,self.z+.01*speed))


def solve(c,row,capture=None):
    b,m,v,xml,path,start,finish,release = build(c)
    row["assets_sha256"] = digest(xml.encode())
    servo = instruments.loop(b,m,v,c)
    metadata={}
    live=c.get("instrument",False)
    if live:
        # Only calibrated fixture dimensions are common to both policies.
        plan={key:c[key] for key in ("depth","height","route","left","right","passby","inset",
                                      "target","tempo","offset","instrument","approach","jaw_wait") if key in c}
        if c["mode"]=="A":
            cam=imaging.Synthetic(register.COUNTER,c["seed"],blind=c.get("blind",0))
            def locate():
                return register.capture_fit(cam,m,v,lambda p:register.worktop(
                    p,height=plan["height"],depth=plan["depth"]))
            estimate,errors=locate()
            row["retries"]=int(bool(errors))
            metadata.update(start_faults=errors)
            if not estimate:
                row.update(metrics=metadata,events=["unregistered"],event_s={"unregistered":0.},
                           cause="perception",outcome="fail")
                return
            nominal=np.array([NEAR+plan["inset"]-plan.get("offset",.06),ORIGIN+.048])
            plan.update(cup=estimate.cup,reference_z=estimate.surface-TOP,
                        reference_shift=np.subtract(estimate.post,nominal))
            metadata.update(table_error_mm=(plan["reference_z"]-c["dz"])*1000,
                            post_error_mm=np.linalg.norm(plan["reference_shift"]-c["post_shift"])*1000,
                            cup_error_mm=np.linalg.norm(np.subtract(estimate.cup,c["cup"]))*1000)
        else:
            plan.update(cup=c["cup"],reference_z=c["dz"],reference_shift=c["post_shift"])
        path,start,finish,release=trajectory(plan)
    mon = Monitor(b,m,v,servo)
    guides=mon.center_recorder(metadata)
    tcp,plate,cup = v.site("atcp").xpos,v.body("cleaner"),v.body("vessel")
    mug_start,first = cup.xpos.copy(),plate.xpos.copy()
    grip = m.geom("grip").id
    mug = m.geom("cup").id
    table = m.geom("surface").id
    tile = {m.geom("tile"+str(i)).id:i for i in range(9)}
    allowed = {(p,grip) for p in mon.pad}
    area = Area(c.get("depth",.61))
    sensor = Pressure(c)
    tare = (b.d.palm_kg+2*(.044+.065)+.22)*9.81
    delay=c.get("approach",1.)-1.
    close = 1.05+delay
    wait=c.get("jaw_wait",0.)
    take=round(1.55+delay+wait,6)
    if wait:
        from .rack import schedule
        assert abs(take-path.t[2])<1e-6
        metadata["jaw_schedule"]={"scrub":schedule(c,close,take,release,path.t[-3])}
    down=np.zeros(2)
    sample = round(.005/b.dt)
    frames = 0
    grasped = False
    relative = None
    travel = slip = tilt_peak = spill = displaced = max_load = max_angle = 0.
    history,observed,loads = deque(maxlen=5),[],[]
    wrench = np.zeros(6)
    old = plate.xpos[:2].copy()
    steps = round(path.duration/b.dt)
    from .wrist_load import on_path
    def phase_at(t):
        return ("Approach" if t<close else "Preload" if t<start else "Scrub" if t<finish
                else "Release" if t<release+.5+wait else "Retreat")
    wrist=on_path(servo,c,steps,phase_at)
    clear = pad_clear = .30
    touched = None
    backing = m.geom("backing").id
    arm_ids = [m.geom("a"+k).id for k in ("fore","palm","upper")]
    zcommand = 0.
    lost=over=0.
    for i in range(steps):
        t = i*b.dt
        if t+1e-7 >= servo.next:
            sensor.sample(t,mon.forces[0][2],tare,path.t[3]<=t<finish)
            xyz = path.at(t)[0]
            zcommand = sensor.z*min(1.,max(0.,(release-t)/.8))
            xyz[2] += zcommand
            if t<close or t>=release:
                drive = np.clip(1200*(.032-servo.gap()),-10.,10.)
            else:
                drive = -min(1.,.2+(t-close)/.2)*c.get("squeeze",b.d.squeeze)
            if c.get("both"):
                closed=close<=t<release
                drive=instruments.Jaws(.032,1200.,10.,(drive,drive,None,None) if closed else ())
            targets=[[*xyz,0,0,0]]
            if c.get("both"):
                targets.append(standby(c,STOW))
            servo.drive(targets,close=drive)
            if live and c["mode"]!="M":
                lost=lost+.005 if 1.4+delay+wait<=t<release and servo.sensor.contacts()<2 else 0.
                over=over+.005 if start<=t<finish and sensor.force>18. else 0.
                if lost>=.060-1e-7 or over>=.050-1e-7 or servo.stale:
                    fault="timeout" if servo.stale else "grip_abort" if lost>.05 else "force_abort"
                    if wrist and wrist.n:
                        wrist.finish(metadata,mon)
                    row.update(metrics=dict(**metadata,**servo.metrics(),force_N=sensor.force,travel_s=t,
                                           prior_flags=mon.events),events=[fault],event_s={fault:t},
                               cause="control",outcome="fail")
                    return
        if guides:
            guides.before()
        if wrist and wrist.drive:
            wrist.drive.update(i)
        mj.mj_step(m,v)
        if wrist:
            wrist.sample()
        if guides:
            guides.observe(t)
        if c.get("check_descent"):
            j=int(t>=close)
            down[j]=max(down[j],-min(v.qvel[servo.dof[::6]]))
        if i%sample:
            continue
        if v.time<t:
            row.update(outcome="fail",metrics={"instability_s":t},events=["solver"],cause="simulation")
            return
        pairs = mon.sample(t,sample*b.dt,allowed)
        if not mon.events.get("cup_hit"):
            pad_clear = min(pad_clear,mj.mj_geomDistance(m,v,backing,mug,.30,None))
            clear = min(clear,*(mj.mj_geomDistance(m,v,id_,mug,.3,None) for id_ in arm_ids))
        held = {x for x,y in pairs if y==grip and x in mon.pad}
        reaction = np.zeros(9)
        for j,(a,g) in enumerate(pairs):
            if a==table and g in tile or g==table and a in tile:
                mj.mj_contactForce(m,v,j,wrench)
                reaction[tile[g if a==table else a]] += wrench[0]
            if mug in (a,g) and table not in (a,g):
                touched = touched or m.geom(g if a==mug else a).name
                mon.flag("cup_hit",True)
        force = float(sum(reaction))
        xy = plate.xpos[:2]
        dist = np.linalg.norm(xy-old)
        old[:] = xy
        R = plate.xmat.reshape(3,3)
        angle = math.degrees(math.acos(min(1,max(-1,R[2,2]))))
        tilt = math.degrees(math.acos(min(1,max(-1,cup.xmat[8]))))
        displaced = max(displaced,np.linalg.norm(cup.xpos-mug_start))
        tilt_peak = max(tilt_peak,tilt)
        # 15 mm assumed freeboard. No dynamics of the liquid.
        spill = max(spill,.03*math.sin(math.radians(tilt))-.015*math.cos(math.radians(tilt)))
        if 1.42+delay+wait<t<=take:
            relative = R.T@(tcp-plate.xpos)
            grasped |= len(held)==2
        shift = 0.
        if take<t<release:
            shift = np.linalg.norm(R.T@(tcp-plate.xpos)-relative)
            slip = max(slip,shift)
            mon.flag("grip",len(held)!=2,.05)
            mon.flag("slip",shift>.010)
        history.append(force)
        if t>.25:
            max_load = max(max_load,sum(history)/len(history))
            mon.flag("overforce",max_load>20.)
        if start<=t<finish:
            loads.append(force)
            observed.append(sensor.force)
            max_angle = max(max_angle,angle)
            travel += dist
            mon.flag("contact",force<2.,.1)
            if 7<=force<=13:
                area.add(xy,R,reaction,dist)
        if capture and t+1e-6>=frames/capture.fps:
            from .film import camera
            cams = [camera((.46,.16,.83),1.77,130,-42),camera(plate.xpos+[0,0,.065],.46,139,-16)]
            phase=phase_at(t)
            capture.frame(m,v,t,dict(force_N=force,estimate_N=sensor.force,
                  drift_mm=shift*1000,area=100*area.result()["area"],x=xy[0],y=xy[1],trim_mm=zcommand*1000),
                  cams,[("Normal load","force_N","N",13),("Wrist estimate","estimate_N","N",13),
                        ("Grip drift","drift_mm","mm",10),("Scrubbed","area","%",None)],phase)
            frames += 1
    coverage = area.result(mug_start)
    if wrist:
        wrist.finish(metadata,mon)
    if c.get("check_descent"):
        metadata.update(approach_mps=down[0],work_descent_mps=down[1])
        mon.flag("descent",max(down)>.12)
    loads = np.array(loads)
    fraction = np.mean((loads>=7)&(loads<=13))
    error = np.linalg.norm(plate.xpos-first)
    clearance = tcp[2]-plate.xpos[2]-c.get("height",HOME)
    for name,flag in [("acquire",not grasped),("area",coverage["area"]<.9),
                ("edge",coverage["edge"]<.8),("corner",min(coverage["corners"])<.65),
                ("pressure",fraction<.9),("moved",displaced>.003 or tilt_peak>4),("spill",spill>0),
                ("park",error>.020 or force<.5),("release",bool(held) or clearance<.075)]:
        mon.flag(name,flag)
    if live and c["mode"]=="A":
        pose,errs=locate()
        row["retries"]+=int(bool(errs))
        metadata.update(end_faults=errs)
        if pose:
            cp=np.linalg.norm(np.subtract(estimate.cup,pose.cup))
            dp=np.linalg.norm(np.subtract(estimate.post,pose.post))
            metadata.update(cup_seen_mm=cp*1000,pad_seen_mm=dp*1000)
        accepted=bool(pose and cp<=.003 and dp<=.020)
        metadata["accepted"]=accepted
        mon.flag("unverified",not accepted)
    mon.finish(row,dict(**metadata,**coverage,arm_gap_mm=clear*1000,pad_gap_mm=pad_clear*1000,hit=touched,pressure_band=fraction,pad_peak_deg=max_angle,
                 force_N=np.percentile(loads,[1,5,50,95,99]),force_max_N=max_load,
                 measurement_mae_N=np.mean(np.abs(loads-observed)),mean_N=np.mean(loads),
                 mug_mm=displaced*1000,mug_deg=tilt_peak,overflow_mm=spill*1000,
                 park_mm=error*1000,retreat_mm=clearance*1000,grasped=grasped,
                 slip_mm=slip*1000,travel_m=travel,duration_s=path.duration,
                 trim_mm=sensor.z*1000))
