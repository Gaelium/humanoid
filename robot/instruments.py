"""Coherent actuator variation, physical sensor channels and a delayed servo interface."""
from collections import deque
from dataclasses import dataclass
import math
import xml.etree.ElementTree as ET

import numpy as np

from .machine import Servo, vec
from . import package


def tolerances(xml,seed,b):
    """Fold the exact manufacturing sample into the tracked MJCF asset."""
    r = np.random.default_rng([seed,318])
    root = ET.fromstring(xml)
    for arm,tag in b.arms:
        for name in ("upper","fore"):
            node = root.find(f".//body[@name='{tag}{name}']")
            rod = node.find("geom")
            end = b.d.link+r.uniform(-.00035,.00035)
            z=b.bridge if name=="fore" else 0.
            rod.set("fromto",vec([0,0,z,end,0,z]))
            if z and b.packed:
                package.set_length(node,tag,end,z,b.remote)
            elif z:
                node.find(f"geom[@name='{tag}drop']").set("fromto",vec([end,0,0,end,0,z]))
            node.find("body").set("pos",vec([end,0,0]))
        for name in ("block","upper","fore","palm"):
            # Apply the same manufacturing draw to all portions of a split
            # link and keep subsequent joint and drive variations paired.
            names=[name]
            if b.packed:
                names+=package.linked_mass(name)
                if name=="fore" and b.remote:
                    names.append("beltcase")
            elif b.bridge:
                names+=dict(fore=["riser","drop"],palm=["spindle"]).get(name,[])
            factor=r.uniform(.98,1.02)
            for key in names:
                part = root.find(f".//geom[@name='{tag}{key}']")
                part.set("mass",str(float(part.get("mass"))*factor))
    for joint in root.findall(".//joint"):
        if joint.get("name") in b.names:
            joint.set("frictionloss",str(float(joint.get("frictionloss"))*r.uniform(.85,1.15)))
    jaw_loss={}
    for drive in root.find("actuator"):
        if drive.tag=="position":
            for key in ("kp","kv"):
                drive.set(key,str(float(drive.get(key))*r.uniform(.96,1.04)))
        if drive.tag in ("position","velocity"):
            scale = r.uniform(.95,1.)
            drive.set("forcerange",vec([float(x)*scale for x in drive.get("forcerange").split()]))
        elif drive.tag=="motor" and drive.get("joint","") in {"al","ar","bl","br"}:
            gain=r.uniform(.94,1.)
            if drive.get("gear")=="0":
                jaw_loss.setdefault(drive.get("joint")[0],[]).append(gain)
            else:
                drive.set("gear",str(gain))
        elif drive.tag=="general" and drive.get("joint","") in {"al","ar","bl","br"}:
            # Same output force loss and random stream as the simple motor,
            # without changing motor free speed or reflected velocity.
            gain=r.uniform(.94,1.)
            for attr in ("gainprm","biasprm","forcerange"):
                drive.set(attr," ".join(str(float(x)*gain) for x in drive.get(attr).split()))
    for tag,gains in jaw_loss.items():
        assert len(gains)==2
        drive=root.find(f"actuator/general[@joint='{tag}input']")
        gain=sum(gains)/2
        for attr in ("gainprm","biasprm","forcerange"):
            drive.set(attr," ".join(str(float(x)*gain) for x in drive.get(attr).split()))
    return ET.tostring(root,encoding="unicode")


def gravity(d,enc):
    """Static balance about the wrist cut estimated from encoder pitch and nominal masses."""
    ff = np.zeros_like(enc)
    ff[::6] = 9.81*(d.lift_kg+d.upper_kg+d.fore_kg+d.palm_kg+.218-d.counter_kg)
    lever = d.palm_kg*.031+.088*.079+.130*d.offset
    if d.name=="packed" or d.stem_extra:
        lever=package.pitch_moment(d.stem_extra)
        ff[::6]+=2*9.81*package.added_mass(d.stem_extra)
    ff[4::6] = -9.81*lever*np.cos(enc[4::6])
    return ff


@dataclass(frozen=True)
class Jaws:
    """Per-finger aperture commands. A finite force overrides an individual axis."""
    half_gap: float
    gain: float = 1200.
    limit: float = 12.
    force: tuple = ()

    def feedback(self,measured):
        trim=np.clip(self.gain*(self.half_gap-measured),-self.limit,self.limit)
        if not self.force:
            return trim
        force=np.asarray(self.force,dtype=float)
        return np.where(np.isnan(force),trim,force)


class Sensors:
    """Simulation boundaries for output encoders and contact strips."""
    def __init__(self,servo,seed,home):
        self.s = servo
        self.base_home = home
        self.wq = servo.m.jnt_qposadr[servo.m.actuator_trnid[servo.wheel,0]]
        r = np.random.default_rng([seed,9001])
        self.res = np.tile([.1/4096,*([math.tau/4096]*3),.6*math.tau/4096,math.tau/4096],servo.n)
        if servo.wrist_clock:
            self.res[servo.wrist_index]=math.tau/4096/servo.wrist_ratio
        self.zero = r.uniform(-1.,1.,len(servo.q))*np.tile([.00030,.0008,.0008,.001,.001,.001],servo.n)
        self.scale = servo.d.wheel_radius*r.uniform(.997,1.003,2)
        from .pad_shape import aliases
        self.pad_alias=aliases(servo.m)
        self.pads = {servo.m.geom(t+k+"pad").id for t in
                     ("a" if s==1 else "b" for s in servo.sides) for k in "lr"}

    def position(self):
        s = self.s
        raw = s.v.qpos[s.q]
        enc = np.rint((raw+self.zero)/self.res)*self.res
        # This residual is applied only to the implicit inner motor feedback.
        return enc,enc-raw

    def gap(self):
        return np.rint(self.s.v.qpos[self.s.gap_q]*10000)*.0001

    def odometry(self):
        turns = np.rint(self.s.v.qpos[self.wq]*(4096/math.tau))*(math.tau/4096)
        a,b = turns*self.scale
        return self.base_home+(a+b)*.5,(b-a)/self.s.d.track

    def contacts(self,tag=None):
        # Binary strips can detect touch but cannot name the contacted object.
        raw=self.s.v.contact.geom.ravel()
        if self.pad_alias:
            raw={self.pad_alias.get(g,g) for g in raw}
        touched=self.pads.intersection(raw)
        return len(touched) if tag is None else sum(self.s.m.geom(p).name[0]==tag for p in touched)


class Instrumented(Servo):
    """The local motor loop retains its ordered command on packet loss.

    No qfrc_bias or base pose goes into this loop. Reference time and sensor
    latency are distinct from the physical clock used for scoring.
    """
    def __init__(self,b,m,v,c,home):
        super().__init__(b,m,v)
        self.sensor = Sensors(self,c["seed"],home)
        self.link = np.random.default_rng([c["seed"],195])
        self.loss = c.get("packet_loss",self.link.uniform(.01,.05))
        self.delay = c.get("delay_ticks",int(self.link.integers(2,6)))
        self.queue = deque()
        self.previous = None
        self.regulator = None
        self.stale = False
        self.age = -1
        self.err_sq = np.zeros_like(self.cmd)
        self.max_err = np.zeros_like(self.cmd)
        self.total = self.dropped = self.streak = self.longest = 0

    def gap(self):
        return self.sensor.gap()

    def drive(self,targets,base_x=0.,base_vel=0.,close=None,**kw):
        enc,residual = self.sensor.position()
        super().drive(targets,base_x,base_vel,close,gravity=gravity(self.d,enc),
                      wheel_obs=self.sensor.odometry(),**kw)
        proposal = self.v.ctrl.copy()
        if self.wrist_clock:
            proposal[self.wrist_ids]=self.wrist_target
        if self.previous is None:
            self.previous = proposal.copy()
            self.regulator = close if isinstance(close,Jaws) else None
        lost = self.link.random()<self.loss
        self.total += 1
        self.dropped += int(lost)
        self.streak = self.streak+1 if lost else 0
        self.longest = max(self.longest,self.streak)
        self.queue.append(None if lost else (proposal,close if isinstance(close,Jaws) else None))
        self.age += 1
        if self.age*(1000/self.d.rate)>=60:
            self.stale = True
        if len(self.queue)>self.delay:
            nxt = self.queue.popleft()
            if nxt is not None and not self.stale:
                self.previous,self.regulator = nxt
                self.age = self.delay
        # Apply encoder quantization in the inner position loop only.
        if self.wrist_clock:
            residual[self.wrist_index]=0.
            self.wrist_target=self.previous[self.wrist_ids]
            frame=self.previous.copy()
            frame[self.wrist_ids]=self.v.ctrl[self.wrist_ids]
            self.v.ctrl[:]=frame
        else:
            self.v.ctrl[:] = self.previous
        self.v.ctrl[self.ids] -= residual
        if self.regulator is not None:
            self.v.ctrl[self.fingers] = self.regulator.feedback(self.sensor.gap())
        e = abs(enc-self.last)
        self.err_sq += e*e
        self.max_err = np.maximum(self.max_err,e)

    def metrics(self):
        out = super().metrics()
        out.update(delay_ms=self.delay*1000/self.d.rate,frames_sent=self.total,
                   frames_lost=self.dropped,longest_gap_ms=(self.longest+1)*1000/self.d.rate,
                   encoder_rms=np.sqrt(self.err_sq/max(1,self.total)).reshape(-1,6).max(axis=0),
                   encoder_peak=self.max_err.reshape(-1,6).max(axis=0))
        return out


def loop(b,m,v,c,home=0.):
    s = Instrumented(b,m,v,c,home) if c.get("instrument") and c["mode"] in ("E","A") else Servo(b,m,v)
    if b.sample is not None:
        s.play *= np.random.default_rng([b.sample,112]).uniform(.85,1.15,len(s.q))
    return s
