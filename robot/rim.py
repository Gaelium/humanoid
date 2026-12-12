"""Decompose pressure support while the wet rim is carried. No control input."""
import mujoco as mj
import numpy as np


class Patch:
    def __init__(self,m,v,article,record):
        self.m=m
        self.v=v
        self.article=article
        self.ids={m.geom("b"+key+shape).id:(j,i) for j,key in enumerate("lr")
                  for i,shape in enumerate(("pad","strip","nose"))
                  if mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM,"b"+key+shape)>=0}
        self.wrench=np.empty(6)
        self.peak=0.
        self.limit_N=np.zeros((2,3))
        self.impulse=np.zeros((2,3))
        self.record=record
        self.trace=[]
        record.update(normal_peak_N=self.limit_N,normal_impulse_Ns=self.impulse,
                      motion=self.trace,peak_at_s=None,displacement_mm=None,span_at_peak_mm=None)

    def measure(self,t,dt):
        """Contact and closest distance in the full transfer, including withdrawal."""
        rec=self.record
        if "drive" not in rec:
            self.guide=self.m.geom("bguide").id
            self.opening=[self.v.joint(k).qpos for k in ("bl","br")]
            self.drives=[self.v.actuator(k).force for k in ("bl","br")]
            rec.update(drive=[],guide_mm=150.,guide_s=None,guide_N=0.,guide_ms=0.)
        gap=1000*mj.mj_geomDistance(self.m,self.v,self.article,self.guide,.15,None)
        if gap<rec["guide_mm"]:
            rec.update(guide_mm=gap,guide_s=t)
        save=round(t/dt)%20==0
        if gap<=0. or save:
            reaction=0.
            force=[0.,0.]
            for i,(a,b) in enumerate(self.v.contact.geom):
                if a==self.article:
                    a,b=b,a
                if b!=self.article or (a not in self.ids and a!=self.guide):
                    continue
                mj.mj_contactForce(self.m,self.v,i,self.wrench)
                if a==self.guide:
                    reaction+=self.wrench[0]
                else:
                    force[self.ids[a][0]]+=self.wrench[0]
            if reaction>0.:
                rec["guide_ms"]+=1000*dt
                rec["guide_N"]=max(rec["guide_N"],reaction)
            if save:
                rec["drive"].append([t,gap,1000*sum(q[0] for q in self.opening),
                                     *[f[0] for f in self.drives],*force])
        return .001*gap

    def sample(self,t,dt,origin,rotation,delta):
        forces=np.zeros((2,3))
        points=[[],[]]
        for i,(a,b) in enumerate(self.v.contact.geom):
            if a==self.article:
                a,b=b,a
            if b!=self.article or a not in self.ids:
                continue
            side,piece=self.ids[a]
            mj.mj_contactForce(self.m,self.v,i,self.wrench)
            normal=max(0.,self.wrench[0])
            forces[side,piece]+=normal
            if normal>.05:
                points[side].append(rotation.T@(self.v.contact.pos[i]-origin))
        np.maximum(self.limit_N,forces,out=self.limit_N)
        self.impulse+=forces*dt
        slip=np.linalg.norm(delta)
        save=round(t/dt)%20==0
        if slip>self.peak or save:
            spans=np.array([np.ptp(p,axis=0) if p else np.zeros(3) for p in points])*1000
            if slip>self.peak:
                self.peak=slip
                self.record.update(peak_at_s=t,displacement_mm=1000*delta,span_at_peak_mm=spans,
                                   normal_at_peak_N=forces)
            if save:
                self.trace.append([t,*list(1000*delta),*list(forces.sum(axis=0)),
                                   min(spans[:,0]),min(spans[:,2])])
