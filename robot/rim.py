"""Decompose pressure support while the wet rim is carried. No control input."""
import mujoco as mj
import numpy as np


def projected(delta,axis,half,radius,height,witness):
    """Cylinder to box separation lower bound in the box frame.

    delta points from box to cylinder. The longitudinal axis is a unit
    vector. Any witness, including an incorrect one, only suggests a
    direction to test using analytic support functions.
    """
    d=delta-np.clip(delta,-half,half)
    radial=d-axis*(axis@d)
    normals=np.vstack((np.eye(3),axis,d,radial,witness))
    lengths=np.linalg.norm(normals,axis=1)
    normals=normals[lengths>1.e-9]/lengths[lengths>1.e-9,None]
    axial=np.abs(normals@axis)
    # Cross product avoids loss of significance close to the cylinder axis.
    lateral=np.linalg.norm(np.cross(normals,axis),axis=1)
    return float(np.max(np.abs(normals@delta)-np.abs(normals)@half-height*axial-radius*lateral))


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
        self.series=None
        self.bound=False
        self.trace=[]
        record.update(normal_peak_N=self.limit_N,normal_impulse_Ns=self.impulse,
                      motion=self.trace,peak_at_s=None,displacement_mm=None,span_at_peak_mm=None)

    def panels(self):
        rear=self.m.geom("bguide").id
        front=mj.mj_name2id(self.m,mj.mjtObj.mjOBJ_GEOM,"bfront")
        self.guides=(rear,) if front<0 else (rear,front)
        return rear

    def guard(self,audit=None):
        self.guide=self.panels()
        if (self.m.geom_type[self.article]!=mj.mjtGeom.mjGEOM_CYLINDER or
                any(self.m.geom_type[g]!=mj.mjtGeom.mjGEOM_BOX for g in self.guides)):
            raise ValueError("Unsupported guide or plate")
        self.series=next((r for r in audit.readers if r.dof==self.m.joint("binput").dofadr[0]),None) if audit else None
        self.witness=np.zeros(6)
        self.bound=True
        self.record.update(bound_mm=150.,bound_s=None,contact_mm=None,contact_N=0.,contact_ms=0.,
                           contact_s=None,drive_source="spring" if audit else "actuator")

    def watch(self,t,dt):
        contact=self.v.contact
        if not self.bound:
            return
        if self.guide not in contact.geom and (len(self.guides)==1 or self.guides[1] not in contact.geom):
            return
        rec=self.record
        total=0.
        for i,(a,b) in enumerate(contact.geom):
            if not ((a==self.article and b in self.guides) or (a in self.guides and b==self.article)):
                continue
            mj.mj_contactForce(self.m,self.v,i,self.wrench)
            total+=self.wrench[0]
            d=1000*contact.dist[i]
            if rec["contact_mm"] is None or d<rec["contact_mm"]:
                rec.update(contact_mm=d,contact_s=t)
        if total>0.:
            rec["contact_ms"]+=dt*1000
            rec["contact_N"]=max(total,rec["contact_N"])

    def measure(self,t,dt):
        """Contact and closest distance in the full transfer, including withdrawal."""
        rec=self.record
        if "drive" not in rec:
            self.guide=self.panels()
            self.opening=[self.v.joint(k).qpos for k in ("bl","br")]
            self.drives=[self.v.actuator(k).force for k in ("bl","br")]
            rec.update(drive=[],guide_mm=150.,guide_s=None,guide_N=0.,guide_ms=0.)
        gap=float("inf")
        bound=float("inf")
        for g in self.guides:
            value=1000*mj.mj_geomDistance(self.m,self.v,self.article,g,.15,
                                          self.witness if self.bound else None)
            gap=min(gap,value)
            if self.bound:
                mat=self.v.geom_xmat[g].reshape(3,3).T
                delta=mat@(self.v.geom_xpos[self.article]-self.v.geom_xpos[g])
                axis=mat@self.v.geom_xmat[self.article].reshape(3,3)[:,2]
                radius,height,_=self.m.geom_size[self.article]
                guess=mat@(self.witness[:3]-self.witness[3:]) if value<150. else np.zeros(3)
                bound=min(bound,projected(delta,axis,self.m.geom_size[g],radius,height,guess))
        if gap<rec["guide_mm"]:
            rec.update(guide_mm=gap,guide_s=t)
        if self.bound and bound*1000<rec["bound_mm"]:
            rec.update(bound_mm=bound*1000,bound_s=t)
        save=round(t/dt)%20==0
        if gap<=0. or save:
            reaction=0.
            force=[0.,0.]
            for i,(a,b) in enumerate(self.v.contact.geom):
                if a==self.article:
                    a,b=b,a
                if b!=self.article or (a not in self.ids and a not in self.guides):
                    continue
                mj.mj_contactForce(self.m,self.v,i,self.wrench)
                if a in self.guides:
                    reaction+=self.wrench[0]
                else:
                    force[self.ids[a][0]]+=self.wrench[0]
            if reaction>0.:
                rec["guide_ms"]+=1000*dt
                rec["guide_N"]=max(rec["guide_N"],reaction)
            if save:
                effort=[self.series.force]*2 if self.series else [f[0] for f in self.drives]
                rec["drive"].append([t,gap,1000*sum(q[0] for q in self.opening),*effort,*force])
        return bound if self.bound else .001*gap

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


class Support:
    """Plate support from the pad patches. Measurement only, including tray reactions."""
    def __init__(self,m,v,c,checks,targets):
        self.m,self.v=m,v
        self.article=m.geom("ceramic").id
        self.dt=m.opt.timestep
        self.index={j:i for j in range(m.ngeom) for i,key in enumerate("lr")
                    if m.geom(j).name in ["b"+key+tail for tail in ("pad","nose","strip")]}
        self.dest=targets
        self.weight=c["mass"]*9.81
        self.mu=c["mu"]
        self.wrench=np.zeros(6)
        self.history=[]
        self.plate=v.joint("plate").qvel
        self.rack=[v.joint("b"+key).qvel for key in "lr"]
        self.period=round(.005/self.dt)
        self.stride=round(.001/self.dt)
        if abs(self.period*self.dt-.005)>1.e-9 or abs(self.stride*self.dt-.001)>1.e-9:
            raise ValueError("Unsupported plate recorder clock")
        checks["support"]=self.out=dict(release=[],first_clear_ms=None,peak=None,slider_mm_s=0.,
                                        first_seat_ms=None,peak_pad_N=0.,peak_seat_N=0.)
        self.recontact=None
        if c.get("direction_check"):
            from .normal_load import Clearance
            self.recontact=Clearance(checks)

    def observe(self,t,when):
        release=when["release"]
        moving=when["lift"]<=t<when["lower"] and round(t/self.dt)%self.period==0
        window=release-.05-1.e-9<=t<=release+.20+1.e-9
        if not (moving or window):
            return
        force=[0.,0.]
        count=[0,0]
        tray=0.
        inset=0.
        rec=self.out
        for j,(a,b) in enumerate(self.v.contact.geom):
            if a==self.article:
                a,b=b,a
            if b!=self.article:
                continue
            if a in self.index:
                mj.mj_contactForce(self.m,self.v,j,self.wrench)
                force[self.index[a]]+=max(0.,self.wrench[0])
                count[self.index[a]]+=1
                inset=max(inset,-1000*self.v.contact.dist[j])
            if a in self.dest:
                mj.mj_contactForce(self.m,self.v,j,self.wrench)
                tray+=max(0.,self.wrench[0])
        rec["peak_pad_N"]=max(rec["peak_pad_N"],max(force))
        if moving:
            self.history.append(force)
        if window:
            ms=(t-release)*1000.
            if self.recontact is not None:
                self.recontact.observe(ms,force,self.dt)
            rec["peak_seat_N"]=max(rec["peak_seat_N"],tray)
            if tray>.05 and rec["first_seat_ms"] is None:
                rec["first_seat_ms"]=ms
            if max(force)<.05 and rec["first_clear_ms"] is None:
                rec["first_clear_ms"]=ms
            left,right=(x[0]*1000 for x in self.rack)
            speed=max(abs(left),abs(right))
            sample=[ms,*force,*count,inset,tray,1000*self.plate[2],left,right]
            if speed>rec["slider_mm_s"]:
                rec.update(slider_mm_s=speed,peak=sample)
            if round((t-release)/self.dt)%self.stride==0:
                rec["release"].append(sample)

    def finish(self,monitor):
        if not self.history:
            monitor.flag("missing_force",True)
            return
        force=np.asarray(self.history)
        ratio=np.sum(force,axis=1)*self.mu/self.weight
        p05=np.percentile(ratio,5)
        self.out.update(samples=len(force),pad_min_N=force.min(axis=0),
                        pad_mean_N=force.mean(axis=0),ratio_min=ratio.min(),ratio_p05=p05,
                        low_ms=5*np.count_nonzero(ratio<1.5))
        monitor.flag("measured_retention",p05<1.5)
