"""Read-only transverse guide diagnostics at the integrator rate."""
import mujoco as mj
import numpy as np


class Recorder:
    def __init__(self,mon,checks):
        self.v=mon.v
        self.dt=mon.b.dt
        self.events=mon.events
        self.parts=[]
        checks["guides"]={}
        for tag,g in mon.b.centers.items():
            joint=self.v.joint(tag+"center")
            stats=dict(peak_mm=0.,speed_m_s=0.,spring_N=0.,stop_ms=0.,probe=[],
                       stop_N=0.,stop_s=None,impulse_Ns=0.,minimum_mm=0.,maximum_mm=0.)
            checks["guides"][tag]=stats
            self.parts.append((joint.id,joint.qpos,joint.qvel,g,stats))

    def probe(self):
        for _,q,_,_,stats in self.parts:
            stats["probe"].append(q[0]*1000.)

    def observe(self,t):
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
            if self.v.nJ:
                mask=(self.v.efc_type==int(mj.mjtConstraint.mjCNSTR_LIMIT_JOINT))&(self.v.efc_id==index)
                for force in self.v.efc_force[mask]:
                    normal=abs(force)
                    if normal>stats["stop_N"]:
                        stats.update(stop_N=normal,stop_s=t)
                    stats["impulse_Ns"]+=normal*self.dt
