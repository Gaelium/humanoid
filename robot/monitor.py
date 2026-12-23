"""Contact summaries shared by kitchen and laundry tasks."""
import math

import numpy as np

from .machine import chassis_metrics


class Monitor:
    def __init__(self,b,m,v,servo):
        self.b,self.m,self.v,self.servo = b,m,v,servo
        self.loads = np.zeros(4 if b.d.caster_half else 3)      # left and right wheel, caster or left and right caster
        self.wheels = {m.geom(n).id:i for i,n in enumerate(("lefttire","righttire","caster"))}
        self.wrench = np.zeros(6)
        self.moments = [v.sensor(tag+"torque").data for _,tag in b.arms]
        self.forces = [v.sensor(tag+"force").data for _,tag in b.arms]
        self.slip = self.max_moment = self.max_force = 0
        self.margin = self.static = 1.
        self.events = {}
        self.clearance=None
        if b.sweep:
            from .bridge import Sweep
            self.clearance=Sweep(b,m,v)
        from .pad_shape import aliases
        self.pad_alias=aliases(m)
        self.pad = {m.geom(tag+k+"pad").id for _,tag in b.arms for k in "lr"}
        self.robot = {i for i in range(m.ngeom) if m.body_rootid[m.geom_bodyid[i]]==m.body("base").id}
        self.ground = {m.geom(n).id for n in ("caster","lefttire","righttire")}
        self.floor = m.geom("floor").id
        self.consecutive = {}
        self.t = 0.

    def center_recorder(self,checks):
        if self.clearance:
            checks["housing"]=self.clearance.result
        if self.b.centers or self.b.jaw_drive:
            from .center_stats import Recorder
            return Recorder(self,checks)
        return None

    def flag(self, name, condition, duration=0.):
        self.consecutive[name] = self.consecutive.get(name,0)+self.delta if condition else 0
        if condition and self.consecutive[name]+1e-8>=duration:
            self.events.setdefault(name,round(max(0,self.t-duration),4))

    def support_loads(self):
        import mujoco as mj
        loads = np.zeros(len(self.loads))
        for i,(a,g) in enumerate(self.v.contact.geom):
            if a==self.floor:
                wheel,sign=g,1
            elif g==self.floor:
                wheel,sign=a,-1
            else:
                continue
            if wheel in self.wheels:
                mj.mj_contactForce(self.m,self.v,i,self.wrench)
                n = self.wheels[wheel]
                if n==2 and len(loads)==4:      # one geom rests on both casters: the side of the contact tells which
                    base = self.v.body("base")
                    n += (self.v.contact.pos[i]-base.xpos)@base.xmat.reshape(3,3)[:,1]<0
                # Contact frame basis vectors are rows. Positive normal acts on geom2.
                loads[n] += sign*(self.v.contact.frame[i,2::3]@self.wrench[:3])
        return loads

    def sample(self,t,delta,allowed):
        self.t,self.delta = t,delta
        self.servo.sense()
        if self.clearance:
            self.flag("housing",self.clearance.observe(t)<.005)
        self.loads += (self.support_loads()-self.loads)*min(1,delta/.05)
        left,right,rear = self.loads[:3]
        d = self.b.d
        span,length = d.track,d.wheel_x-d.caster_x
        # Distance from the centre of pressure to the nearest side of the support polygon.
        if d.caster_half:
            other,wide = self.loads[3],2*d.caster_half
            cop = min(length*(rear+other),length*(left+right),
                      length*min(right*span+other*wide,left*span+rear*wide)/math.hypot(length,span/2-d.caster_half))
        else:
            cop = min(length*rear,length*span*min(left,right)/math.hypot(length,span/2))
        cop = cop/max(1,sum(self.loads))
        static,slide = chassis_metrics(self.v,self.servo)
        if t > .25:
            self.slip += slide*delta
            self.margin = min(self.margin,cop)
            self.static = min(self.static,static)
            self.flag("tip",cop<.03)
            self.flag("traction",self.slip>.03)
        self.max_moment = max(self.max_moment, *(np.linalg.norm(x) for x in self.moments))
        self.max_force = max(self.max_force, *(np.linalg.norm(x) for x in self.forces))
        collisions = []
        pairs = []
        for a,b in self.v.contact.geom:
            a,b = int(a),int(b)
            if self.pad_alias:
                a,b=self.pad_alias.get(a,a),self.pad_alias.get(b,b)
            if b in self.robot:
                a,b = b,a
            # Keep a one-to-one mapping to v.contact for mj_contactForce.
            pairs.append((a,b))
            if a in self.robot and not (a in self.ground and b==self.floor):
                if (a,b) not in allowed and (b,a) not in allowed:
                    collisions.append((self.m.geom(a).name,self.m.geom(b).name if b >= 0 else "fabric"))
        self.flag("collision",bool(collisions),.02)
        if collisions and not hasattr(self,"first_pair"):
            self.first_pair = collisions[0]
        return pairs

    def finish(self,row,metrics):
        if hasattr(self,"audit"):
            for name in self.audit.flags():
                self.flag(name,True)
        values = self.servo.metrics()
        self.flag("reach", values["reach_min_mm"] < 0 or values["limit_excess"]>.0001)
        self.flag("stop", values["hard_stop_excess"]>.002)
        self.flag("speed",values["reference_speed_ratio"]>1.001)
        self.flag("duty",values["duty_ratio"]>1)
        values.update(metrics)
        values.update(tip_mm=self.margin*1000,static_mm=self.static*1000,
              wrist_Nm=self.max_moment,wrist_N=self.max_force,wheel_slip_mm=self.slip*1000,
              interference=getattr(self,"first_pair",None))
        if "deep_contact" in self.events or "contact_geometry" in self.events:
            cause = "simulation"
        elif "reach" in self.events or "speed" in self.events:
            cause = "reference"
        elif set(self.events) & {"duty","stop","collision","tip","traction","grip","drop"}:
            cause = "mechanical-suspect"
        else:
            cause = "unresolved" if self.events else "none"
        row.update(metrics=values,outcome="fail" if self.events else "pass",cause=cause,
                   events=list(self.events),event_s=self.events)
