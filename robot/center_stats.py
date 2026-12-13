"""Jaw actuation and transverse guide diagnostics at the integrator rate."""
import mujoco as mj
import numpy as np


class Recorder:
    def __init__(self,mon,checks):
        self.audit=None
        if mon.b.jaw_drive:
            if mon.b.jaw_drive=="series":
                from .series import Audit
            else:
                from .rack import Audit
            self.audit=mon.audit=Audit(mon.b,mon.v,checks)
        self.v=mon.v
        self.dt=mon.b.dt
        self.events=mon.events
        self.depth=None
        if mon.b.depth_check:
            checks["deepest"]=self.depth=dict(mm=0.,pair=None,t=None)
        self.parts=[]
        self.previous={}
        checks["guides"]={}
        for tag,g in mon.b.centers.items():
            joint=self.v.joint(tag+"center")
            stats=dict(peak_mm=0.,speed_m_s=0.,spring_N=0.,stop_ms=0.,probe=[],
                       stop_N=0.,stop_s=None,impulse_Ns=0.,minimum_mm=0.,maximum_mm=0.)
            if "helper" in g:
                stats.update(elastic_N=0.,energy_mJ=0.,combined_N=0.,helper_ms=0.,max_time_s=0.)
            checks["guides"][tag]=stats
            self.previous[joint.id]=abs(joint.qpos[0])
            self.parts.append((joint.id,joint.qpos,joint.qvel,g,stats))

    def probe(self):
        for _,q,_,_,stats in self.parts:
            stats["probe"].append(q[0]*1000.)

    def before(self):
        if self.audit:
            self.audit.before()

    def observe(self,t):
        if self.depth is not None and self.v.ncon:
            c=self.v.contact
            i=c.dist.argmin()
            val=-c.dist[i]*1000.
            if val>self.depth["mm"]:
                self.depth.update(mm=val,pair=[self.v.model.geom(j).name if j>=0 else "fabric" for j in c.geom[i]],t=t)
                if val>5.:
                    self.events.setdefault("deep_contact",t)
        if self.audit:
            self.audit.observe(t)
        for index,q,qd,g,stats in self.parts:
            signed=q[0]*1000.
            offset=abs(q[0])
            stats["peak_mm"]=max(stats["peak_mm"],abs(signed))
            stats["maximum_mm"]=max(stats["maximum_mm"],signed)
            stats["minimum_mm"]=min(stats["minimum_mm"],signed)
            stats["speed_m_s"]=max(stats["speed_m_s"],abs(qd[0]))
            stats["spring_N"]=max(stats["spring_N"],offset*g["spring"])
            if offset>=g["stroke"]:
                stats["stop_ms"]+=1000*self.dt
                if offset>=g["stroke"]+.0005:
                    self.events.setdefault("guide_limit",round(t,6))
            # Constraint rows refer to the state at the start of the step.
            hard=0.
            if self.v.nJ:
                mask=(self.v.efc_type==int(mj.mjtConstraint.mjCNSTR_LIMIT_JOINT))&(self.v.efc_id==index)
                for force in self.v.efc_force[mask]:
                    normal=abs(force)
                    hard+=normal
                    if normal>stats["stop_N"]:
                        stats.update(stop_N=normal,stop_s=t)
                    stats["impulse_Ns"]+=normal*self.dt
            if "helper" in g:
                # Match the start-of-step force record to the starting displacement.
                old=self.previous[index]
                self.previous[index]=offset
                extra=max(0.,old-g["dead"])
                elastic=old*g["spring"]+extra*g["helper"]
                if extra>0.:
                    stats["helper_ms"]+=1000*self.dt
                stats["elastic_N"]=max(stats["elastic_N"],elastic)
                stats["energy_mJ"]=max(stats["energy_mJ"],500*(old**2*g["spring"]+extra**2*g["helper"]))
                if elastic+hard>stats["combined_N"]:
                    stats.update(combined_N=elastic+hard,max_time_s=t)
