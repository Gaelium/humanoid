"""F40d. Apply one stage cap and observe the entire B jaw at integration rate."""
import math
from .ledger import digest
from .rack import RADIUS


class Handle:
    def __init__(self,c,audit,out):
        cap=c["handle_cap"]
        if (cap not in (None,30.,28.) or c.get("jaw_drive")!="series" or not c.get("jaw_wait")
            or c.get("task")!="unload" or c.get("series",{}).get("force")!=31.5):
            raise ValueError("Door grip diagnostic needs the registered unloaded return and series limit")
        self.cap=cap
        self.r=audit.tags["b"]
        self.dt=audit.dt
        self.ticks=round(.005/self.dt)
        if self.ticks<1 or not math.isclose(self.ticks*self.dt,.005):
            raise ValueError("Handle sample period must be an integer number of steps")
        self.start=None
        self.stage=None
        self.command=None
        self.step=0
        out["door_grip"]=self.log=dict(cap_N=cap,trace=[],stages={},pre_sha256=None)

    def apply(self,name,force):
        if name=="doorclose":
            self.command=force if self.cap is None else max(-self.cap,force)
            return self.command
        return force

    def begin(self,v,t):
        if self.start is not None:
            return
        self.start=t
        self.log["start_s"]=t
        # Identical MuJoCo states at entry. Compare actuator and controller
        # observations through rack return independently in the report.
        self.log["pre_sha256"]=digest(b"".join(x.tobytes() for x in
              (v.qpos,v.qvel,v.qacc_warmstart,v.act,v.ctrl)))

    def record(self,name,t):
        r=self.r
        if name!=self.stage:
            self.stage=name
            self.local=self.log["stages"].setdefault(name,dict(peak_N=0.,at_s=None,over_ms=0.,
                           first_over_s=None,sign_N=0.,steps=0))
        m=self.local
        m["steps"]+=1
        if abs(r.force)>m["peak_N"]:
            m.update(peak_N=abs(r.force),sign_N=r.force,at_s=t)
        if abs(r.force)>36.:
            if m["first_over_s"] is None:
                m["first_over_s"]=t
            m["over_ms"]+=self.dt*1000.
        if self.start is None:
            return
        if self.step%self.ticks==0 and 240<=self.step//self.ticks<=330:
            self.log["trace"].append([self.step//self.ticks*5,self.command,r.force,
                       1000.*RADIUS*r.v,1000.*r.previous,1000.*r.loop.demand])
        self.step+=1
