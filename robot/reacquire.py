"""G9. Delayed local signals, applied object motion, continuous retreat and reacquisition."""
from math import atan2,acos,degrees
from time import perf_counter

import mujoco as mj
import numpy as np

from . import depth,depth_pose,home,home_motion as motion,home_view,home_percept,side_view
from . import instruments
from .ledger import canonical,digest
from .monitor import Monitor
from .sensor_link import Link
from .wrist_load import on_path

RATE=200
SPAN=80
WAIT=700
ONSET=dict(still=-100,early=84,late=446)


def pose_after(world,body):
    """Read only for the scorer and the two known-geometry controls."""
    x,y,_=body.xpos
    yaw=atan2(body.xmat[3],body.xmat[0])
    if world.get("neighbors") or world["item"] not in ("cup","block","spoon"):
        raise ValueError("This comparison uses an open counter")
    return dict(world,x=x-world["drive"],y=y,yaw=yaw)


class Camera:
    def __init__(self,c):
        self.cam=home_view.calibration(c["camera_mount"])
        self.sensor=depth.Synthetic(self.cam,c["seed"])
        self.eye=self.sensor.origin.copy()
        self.vec=self.sensor.vec.copy()

    def observe(self,m,v):
        # Move the physical generator, never send its extrinsics or noise to the detector.
        body=v.body("base")
        r=body.xmat.reshape(3,3)
        self.sensor.origin=r@self.eye+body.xpos
        self.sensor.vec=np.ascontiguousarray(self.vec@r.T)
        return self.sensor.read(m,v)


def discover(task,cam,image):
    d,info=depth_pose.estimate(task,cam,image)
    return side_view.include(cam,image,d),info


def planning(c,d):
    cmd,p,info=home_percept.policy(c,d)
    result=dict(executed=info["executed"],stops=info["stops"],selected=info.get("selected"))
    if not result["executed"]:
        return None,dict(result,refusal="reference")
    best=info["stops"][info["selected"]]
    if best["screen"]["mm"]<0.:
        return None,dict(result,executed=False,refusal="predicted_overlap")
    knots=[p.names,p.grips,float(p.gap),float(p.effort),list(map(float,p.path.t)),p.path.values.tolist()]
    result.update(time_s=p.duration,path_sha256=digest(canonical(knots).encode()),grip=p.names.index("Grip"),
                  stop_m=cmd["room"]["drive"],gap_mm=1000.*p.gap,effort_N=p.effort)
    return p,result


def width_limit(width):
    return width-max(.004,.07*width)


class Guard:
    def __init__(self,p):
        j=p.names.index("Grip")
        self.arm=p.grips[j]
        if self.arm not in ("a","b"):
            raise ValueError("G9 needs one active hand")
        self.take=round(p.path.t[j+1]*RATE)
        self.close=round(p.path.t[j]*RATE)
        self.limit=width_limit(motion.contact(p.scene)[1])
        self.pair=[]
        self.gaps=[]
        self.minimum=None
        self.warned=None
        self.reason=None

    def read(self,i,packet):
        if not self.close<=i<self.take:
            return
        at=0 if self.arm=="a" else 2
        gap=sum(packet.gap()[at:at+2])
        self.minimum=gap if self.minimum is None else min(gap,self.minimum)
        if i>=self.take-24:
            self.pair.append(packet.contacts(self.arm)==2)
            self.gaps.append(gap)
        if gap<self.limit:
            why="narrow"
        elif i+1==self.take and (np.mean(self.pair)<.90 or np.median(self.gaps)<.002):
            why="contact"
        else:
            return
        if self.warned is None:
            self.warned,self.reason=i,why

    def report(self):
        return dict(arm=self.arm,minimum_read_mm=None if self.minimum is None else self.minimum*1000.,
                    threshold_mm=self.limit*1000.,reason=self.reason,
                    warning_s=None if self.warned is None else self.warned/RATE,
                    observed_ms=len(self.pair)*5,contact_ms=sum(self.pair)*5)


def reverse(p,t):
    _,pair,x,vel,_=p.at(max(0.,round(t,7)))
    return "Back out",pair,x,-vel,""


def stand(name):
    return name,motion.stowed(),0.,0.,""


class Session:
    """A single continuously stepped plant. Observations can change future commands only."""

    def __init__(self,c,row,capture):
        self.c,self.row,self.capture=c,row,capture
        self.world=d=home_view.environment(c)
        self.z=home_view.configuration(c,d)
        self.b,self.m,self.v,xml=home_view.initial(c,d)
        b,m,v=self.b,self.m,self.v
        self.dt=b.dt
        self.count=round(1./RATE/b.dt)
        self.servo=instruments.loop(b,m,v,self.z)
        self.mon=Monitor(b,m,v,self.servo)
        self.guide_checks={}
        self.guides=self.mon.center_recorder(self.guide_checks)
        self.i=0
        self.frames=[]
        self.wrist=on_path(self.servo,self.z,SPAN*RATE*self.count,self.phase)
        self.link=Link(c["feedback_ms"]) if c["mode"] in ("E","A") else None
        self.camera=Camera(c)
        row["assets_sha256"]=digest(xml.encode())
        self.item=v.body("article")
        self.first=self.item.xpos.copy()
        self.obj=m.body("article").id
        self.begin=ONSET[c["pulse"]]
        self.force=-m.body_mass[self.obj]*8.6
        self.measured=None
        self.ctrl_s=0.
        self.stats=dict(initial_sha256=home.state_hash(v),room_sha256=digest(canonical(d).encode()),
                        plans=[],observations=[],attempts=[],max_forced_mm=0.,tilt_deg=0.,
                        peak_excess_N=0.,max_pre_mm=0.,tilt_pre_deg=0.,clock_hz=RATE,
                        applied_N=0. if c["pulse"]=="still" else self.force,executed=False)
        self.attempt=0
        self.notice=None
        self.rest=0.
        self.before=True
        self.body_geoms=set(map(int,np.flatnonzero(m.geom_bodyid==self.obj)))
        self.support=m.geom("surface").id
        self.permitted={(i,j) for i in self.mon.pad for j in self.body_geoms}
        self.w=np.empty(6)

    def phase(self,t):
        return self.frames[min(len(self.frames)-1,max(0,int(t*RATE+1.e-7)))]

    def fail(self,event):
        self.mon.events.setdefault(event,self.i/RATE)

    def sense(self):
        # Diagnostic depth is created at image time. Fit consumes range alone.
        start=perf_counter()
        im=self.camera.observe(self.m,self.v)
        info=dict(time_s=self.i/RATE,image_sha256=digest(im.astype("<u2").tobytes()))
        self.stats["observations"].append(info)
        try:
            d,extra=discover(self.c["task"],self.camera.cam,im)
        except depth_pose.Unseen as exc:
            info.update(rejected=str(exc))
            d=None
        else:
            info.update(detector=extra,estimate=d)
        self.ctrl_s+=perf_counter()-start
        return d

    def inspect(self,t,pairs,phase):
        values=self.stats
        loc=self.item.xpos
        tilt=degrees(acos(np.clip(self.item.xmat[8],-1.,1.)))
        values["tilt_deg"]=max(values["tilt_deg"],tilt)
        normal=0.
        for j,(a,b) in enumerate(pairs):
            if a==self.support and b in self.body_geoms or b==self.support and a in self.body_geoms:
                mj.mj_contactForce(self.m,self.v,j,self.w)
                normal+=max(0.,self.w[0])
        self.rest=self.rest+.005 if normal>.05 else 0.
        if self.i<WAIT:
            values["max_forced_mm"]=max(values["max_forced_mm"],home.norm(loc-self.first)*1000.)
        else:
            excess=normal-9.81*self.world["dims"][3]
            values["peak_excess_N"]=max(values["peak_excess_N"],excess)
            if self.c["task"]=="spoon" and excess>10.:
                self.fail("excess")
            if self.before:
                values["max_pre_mm"]=max(values["max_pre_mm"],home.norm(loc-self.measured)*1000.)
                values["tilt_pre_deg"]=max(values["tilt_pre_deg"],tilt)
        return normal

    def step(self,move,opening=.092,effort=0.,task=None,local=0.):
        t=self.i/RATE
        if self.i>=SPAN*RATE:
            raise ValueError("Exhausted the registered motion budget")
        phase,pair,x,vel,closed=move
        self.frames.append(phase)
        forced=self.begin<=self.i<self.begin+24
        self.v.xfrc_applied[self.obj,1]=self.force if forced else 0.
        if abs(self.servo.next-t)>1.e-6:
            raise ValueError("Lost servo tick")
        force=tuple(-effort if s in closed else None for s in "aabb")
        self.servo.drive(pair,x,vel,close=instruments.Jaws(.5*opening,force=force))
        for j in range(self.count):
            now=t+j*self.dt
            self.guides.before()
            self.wrist.drive.update(self.i*self.count+j)
            mj.mj_step(self.m,self.v)
            self.wrist.sample()
            self.guides.observe(now)
            if j:
                continue
            if self.v.time<now or not np.isfinite(self.v.qpos).all():
                raise ArithmeticError("Unstable physical step")
            pairs=self.mon.sample(t,.005,self.permitted)
            normal=self.inspect(t,pairs,phase)
            packet=self.link.grip(t,self.servo.sensor) if self.link else None
            if task:
                task.sample(local,.005,phase,closed,pairs)
            if self.capture and self.i%10==0:
                self.show(t,phase,normal,opening)
        self.i+=1
        return packet

    def show(self,t,name,normal,opening):
        from .film import camera
        focus=self.item.xpos.copy()
        focus[2]+=.035
        cams=[camera((.46,0.,.70),2.35,57,-16),camera(focus,.53,116,-47)]
        arm=0 if self.attempt_gap_arm=="a" else 2
        gap=self.v.qpos[self.servo.gap_q]
        drift=1000.*home.norm(self.item.xpos-self.first)
        info=dict(phase=name,article=self.c["task"],attempt=self.attempt,
                  shift=drift,force_N=self.v.xfrc_applied[self.obj,1],normal=normal,
                  aperture=1000.*sum(gap[arm:arm+2]),request=1000.*opening,
                  snapshots=len(self.stats["observations"]),tip=1000.*self.mon.margin,
                  warning=self.notice or "",x=self.item.xpos[0],y=self.item.xpos[1],z=self.item.xpos[2])
        self.capture.frame(self.m,self.v,t,info,cams,[("Item travel","shift","mm",None),
             ("Jaw opening","aperture","mm",None),("Surface","normal","N",None),
             ("Tip margin","tip","mm",-30)],name)


    def start(self):
        self.attempt_gap_arm="a"
        first=self.sense() if self.c["mode"]=="A" else None
        for j in range(WAIT):
            if j==350 and self.c["policy"]=="look":
                first=self.sense()
            title="First view" if j<80 else "Observe"
            if self.begin<=j<self.begin+24:
                title="External push"
            elif j>=350 and self.c["policy"]=="look":
                title="Second view"
            self.step(stand(title))
        self.measured=self.item.xpos.copy()
        self.reference=pose_after(self.world,self.item)
        speed=home.norm(self.v.joint("object").qvel[:3])
        self.stats.update(post_sha256=home.state_hash(self.v),delta_mm=1000.*(self.measured-self.first),
                          settled_m_s=speed,settled_s=self.rest,
                          desired_mm=1000.*(motion.destination(self.reference)[0]+[self.reference["drive"],0.,0.]))
        if self.rest<.25-1.e-6 or speed>.05:
            self.fail("unsettled")
        return first if self.c["mode"]=="A" else self.reference

    def back_out(self,p,g,trial):
        # The failed grasp has not lifted. Unload at exactly the current grip pose
        # and then traverse the same joint-space-safe waypoints in reverse order.
        pose=p.at(g.close/RATE)
        t0=self.i
        start=self.v.site(g.arm+"tcp").xpos.copy()
        j=0 if g.arm=="a" else 2
        self.before=True
        self.stats["max_pre_mm"]=max(self.stats["max_pre_mm"],home.norm(self.item.xpos-self.measured)*1000.)
        for _ in range(320):
            self.step(("Open after miss",*pose[1:4],""),p.gap)
            gap=sum(self.v.qpos[self.servo.gap_q][j:j+2])
            trial["minimum_mm"]=min(trial["minimum_mm"],gap*1000.)
        for i in range(g.close):
            self.step(reverse(p,(g.close-i)/RATE),p.gap)
        retry=self.attempt==1 and self.c["policy"]=="recover"
        for _ in range(120):
            self.step(stand("Check again" if retry else "Stopped"))
        separation=home.norm(self.v.site(g.arm+"tcp").xpos-start)
        speed=home.norm(self.v.joint("object").qvel[:3])
        trial.update(unwind_s=(self.i-t0)/RATE,withdrawal_mm=separation*1000.,
                     speed_m_s=speed,support_s=self.rest,returned=home.state_hash(self.v))
        if self.rest<.25-1.e-6 or speed>.05 or separation<.060:
            self.fail("retreat")
        if self.stats["max_pre_mm"]>8. or self.stats["tilt_pre_deg"]>12.:
            self.fail("moved_during_retry")

    def execute(self,p,decision,from_tick=0):
        self.attempt+=1
        self.stats["executed"]=True
        self.notice=None
        task=home.Task(self.mon,self.reference,p,start=(self.i-from_tick)/RATE)
        task.offset=decision["stop_m"]
        guard=Guard(p)
        self.attempt_gap_arm=guard.arm
        j=0 if guard.arm=="a" else 2
        trial=dict(number=self.attempt,start_sha256=home.state_hash(self.v),start_s=self.i/RATE,
                   minimum_mm=1.e3,before_mm=1000.*(self.item.xpos-self.measured),completed=False)
        if from_tick:
            trial["resume_s"]=from_tick/RATE
        self.stats["attempts"].append(trial)
        for tick in range(from_tick,round(RATE*p.duration)):
            move=p.at(tick/RATE)
            if tick==guard.close:
                self.before=False
                trial["grip_s"]=self.i/RATE
                trial["width_mm"]=motion.contact(p.scene)[1]*1000.
            packet=self.step(move,p.gap,p.effort,task,tick/RATE)
            if guard.close<=tick<guard.take:
                gap=sum(self.v.qpos[self.servo.gap_q][j:j+2])
                trial["minimum_mm"]=min(trial["minimum_mm"],gap*1000.)
                if packet is not None:
                    guard.read(tick,packet)
                if guard.warned is not None and self.c["policy"] in ("recover","park"):
                    self.notice=guard.reason
                    trial.update(guard=guard.report(),stop_s=self.i/RATE,
                                 before_exit_sha256=home.state_hash(self.v))
                    self.back_out(p,guard,trial)
                    return False
        trial.update(guard=guard.report(),completed=True,end_s=self.i/RATE)
        scores=task.result()
        self.mon.events.update(task.failures)
        trial["action"]={k:v for k,v in scores.items() if k!="trace"}
        return True

    def work(self):
        d=self.start()
        for i in range(2):
            if d is None:
                self.fail("range")
                return
            start=perf_counter()
            p,decision=planning(self.c,d)
            self.ctrl_s+=perf_counter()-start
            self.stats["plans"].append(decision)
            if not decision["executed"]:
                self.fail(decision["refusal"])
                return
            if self.i/RATE+p.duration>SPAN:
                self.fail("time")
                return
            if self.execute(p,decision):
                return
            if i:
                self.fail("grip_warning")
                return
            d=self.sense()

    def finish(self):
        m=self.stats
        if getattr(self.servo,"stale",False):
            self.fail("timeout")
        m.update(time_s=self.i/RATE,final_sha256=home.state_hash(self.v),
                 feedback_ms=self.link.ms if self.link else None,
                 first_try=bool(m["attempts"] and m["attempts"][0]["completed"]))
        self.row.update(retries=max(0,len(m["attempts"])-1),performance=dict(planning_s=self.ctrl_s))
        self.wrist.finish(m,self.mon)
        self.mon.finish(self.row,m)
        # Retain limits and counters globally and the terminal pose for each
        # action. Detailed drive windows can be regenerated from the recording.
        keep=("tip_mm static_mm wheel_slip_mm reach_min_mm duty_ratio wrist_Nm wrist_N "
              "interference reference_speed_ratio saturated_fraction delay_ms frames_lost "
              "longest_gap_ms frames_sent limit_excess hard_stop_excess encoder_rms encoder_peak").split()
        m.pop("wrist_audit",None)
        m["deepest"]=self.guide_checks["deepest"]
        m["jaw_mm_s"]=max(q["slider_mm_s"] for q in self.guide_checks["jaw_drive"].values())
        metrics=self.row["metrics"]
        self.row["metrics"]=dict(m,**{k:metrics[k] for k in keep if k in metrics})


def solve(c,row,capture=None):
    pairs={"M":["known"],"E":["known"],"A":["stale","look","recover"]}
    if c["policy"] not in pairs[c["mode"]] or c["pulse"] not in ONSET:
        raise ValueError("Invalid observation condition")
    if c["cell"]!="nominal" or c["task"] not in ("block","spoon","cup"):
        raise ValueError("Use the bounded open-counter experiment")
    run=Session(c,row,capture)
    run.work()
    run.finish()
