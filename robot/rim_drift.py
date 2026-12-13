"""Read-only tangential motion and a controlled carry-only impedance study."""
import hashlib
import numpy as np
import mujoco as mj


def surface_velocity(speed,center,point):
    return speed[3:]+np.cross(speed[:3],point-center)


def tangent(delta,normal):
    return delta-normal*(normal@delta)


def usage(wrench,friction,dim):
    if dim not in (3,4,6) or min(friction[:dim-1])<=0 or wrench[0]<=0:
        raise ValueError("Expected a compressive elliptic contact")
    return np.linalg.norm(wrench[1:dim]/friction[:dim-1])/wrench[0]


class Creep:
    def __init__(self,m,v,patch,ratio,observed):
        if m.opt.impratio!=8. or m.opt.cone!=mj.mjtCone.mjCONE_ELLIPTIC or ratio not in (4,8,16):
            raise ValueError("Only the registered elliptic comparisons are supported")
        self.m=m
        self.v=v
        self.plate=patch.article
        self.pad=patch.ids
        self.ratio=ratio
        self.held=False
        self.record=observed["creep"]=dict(ratio=ratio,trace=[],samples=0,absent=0)
        self.disp=np.zeros(3)
        self.path=self.normal=self.saturated=self.peak=0.
        self.wrench=np.empty(6)

    def adjust(self,t,u,start,release):
        if not self.held and start+1.e-7<u<release-1.e-7:
            self.held=True
            self.record.update(start_s=t,initial=hashlib.sha256(
                np.r_[self.v.qpos,self.v.qvel,self.v.ctrl].astype("<f8").tobytes()).hexdigest())
            self.m.opt.impratio=self.ratio
        if self.held and u>=release-1.e-7:
            self.held=False
            self.m.opt.impratio=8.
            self.record.update(end_s=t)

    def ready(self,delta):
        self.vertical=delta[2]

    def sample(self,t,dt,origin,R,delta,drift):
        if not self.held:
            raise ValueError("Carry clock disagrees with the displacement metric")
        v=self.v
        speeds={}
        def velocity(index,point):
            if index not in speeds:
                speed=np.empty(6)
                mj.mj_objectVelocity(self.m,v,mj.mjtObj.mjOBJ_GEOM,index,speed,0)
                speeds[index]=speed
            return surface_velocity(speeds[index],v.geom_xpos[index],point)
        resultant=np.zeros(3)
        distance=normal=saturated=0.
        heights=[[],[]]
        for i,(a,b) in enumerate(v.contact.geom):
            if a==self.plate:
                a,b=b,a
            if b!=self.plate or a not in self.pad:
                continue
            mj.mj_contactForce(self.m,v,i,self.wrench)
            load=self.wrench[0]
            if load<=0.:
                continue
            contact=v.contact[i]
            point=contact.pos
            rel=velocity(a,point)-velocity(b,point)
            projected=tangent(rel,contact.frame[:3])
            resultant+=load*projected
            normal+=load
            distance+=load*np.linalg.norm(projected)
            if usage(self.wrench,contact.friction,contact.dim)>=.99:
                saturated+=load
            if load>.05:
                heights[self.pad[a][0]].append(R[:,2]@(point-origin))
        data=self.record
        data["samples"]+=1
        if normal>0.:
            self.disp+=(dt*1000/normal)*(R.T@resultant)
            self.path+=dt*1000*distance/normal
        else:
            data["absent"]+=1
        self.normal+=dt*normal
        self.saturated+=dt*saturated
        span=min(np.ptp(h) if h else 0. for h in heights)*1000.
        norm=np.linalg.norm(drift)
        z=(delta[2]-self.vertical)*1000.
        if norm>self.peak:
            self.peak=norm
            data.update(peak_s=t,peak_mm=norm*1000.,world_z_mm=z,projected_z_mm=drift[2]*1000.-z,
                        span_mm=span,contact_mm=self.disp.copy(),travel_mm=self.path,
                        saturated_Ns=self.saturated,total_Ns=self.normal)
        if round(t/dt)%20==0:
            data["trace"].append([t,z,drift[2]*1000.-z,*self.disp,self.path,normal,
                                  self.saturated,self.normal,span])
