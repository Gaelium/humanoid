"""Explicit constant-strain triangles. World coordinates integrate in double precision."""
import numpy as np
from typing import Any
import warp as wp
from . import reduction

from .constitutive import membrane,hinges,modulus


@wp.kernel
def elastic(x:wp.array(dtype=wp.vec3d),v:wp.array(dtype=wp.vec3),f:wp.array(dtype=Any),
            faces:wp.array(dtype=wp.vec3i),inverse:wp.array(dtype=wp.vec4),area:wp.array(dtype=float),
            law:wp.vec4,tau:float,pressure:float,air:float,
            hinges_idx:wp.array(dtype=wp.vec4i),bend:wp.array(dtype=float),visc:float,
            high:wp.array(dtype=float)):
    i=wp.tid()
    if i<faces.shape[0]:
        face=faces[i]
        a=face[0]
        b=face[1]
        c=face[2]
        ab=wp.vec3(x[b]-x[a])
        ac=wp.vec3(x[c]-x[a])
        vb=v[b]-v[a]
        vc=v[c]-v[a]
        m=inverse[i]
        p=m[0]*ab+m[2]*ac
        q=m[1]*ab+m[3]*ac
        pdot=m[0]*vb+m[2]*vc
        qdot=m[1]*vb+m[3]*vc
        u=wp.normalize(p)
        w=wp.normalize(q)
        t1=wp.length(p)-1.
        t2=wp.length(q)-1.
        shear=wp.dot(p,q)
        e1=t1+tau*wp.dot(u,pdot)
        e2=t2+tau*wp.dot(w,qdot)
        g=shear+tau*(wp.dot(p,qdot)+wp.dot(q,pdot))
        t=law[3]*g
        pu=(law[0]*e1+law[2]*e2)*u+t*q
        pv=(law[1]*e2+law[2]*e1)*w+t*p
        fb=-area[i]*(m[0]*pu+m[1]*pv)
        fc=-area[i]*(m[2]*pu+m[3]*pv)
        normal=wp.cross(ab,ac)*.5
        speed=wp.dot(wp.normalize(normal),(v[a]+v[b]+v[c])/3.)
        df=-(pressure*wp.abs(speed)+air)*speed*normal/3.
        reduction.add(f,a,df-(fb+fc),high)
        reduction.add(f,b,df+fb,high)
        reduction.add(f,c,df+fc,high)
        wp.atomic_max(high,0,wp.max(wp.abs(t1),wp.abs(t2)))
        wp.atomic_max(high,1,wp.abs(shear))
        wp.atomic_min(high,2,wp.length(normal)/area[i])
    if i<hinges_idx.shape[0]:
        h=hinges_idx[i]
        j=h[0]
        k=h[1]
        l=h[2]
        r=h[3]
        e=wp.vec3(x[k]-x[j])
        f1=wp.vec3(x[l]-x[j])
        f2=wp.vec3(x[r]-x[j])
        axis=wp.normalize(e)
        n1=wp.cross(axis,f1)
        n2=wp.cross(f2,axis)
        angle=wp.atan2(wp.dot(axis,wp.cross(n1,n2)),wp.dot(n1,n2))
        gl=-n1/wp.max(wp.length_sq(n1),1.e-15)
        gr=-n2/wp.max(wp.length_sq(n2),1.e-15)
        gk=-(wp.dot(e,f1)*gl+wp.dot(e,f2)*gr)/wp.max(wp.length_sq(e),1.e-15)
        gj=-(gl+gr+gk)
        da=wp.dot(gl,v[l]-v[j])+wp.dot(gr,v[r]-v[j])+wp.dot(gk,v[k]-v[j])
        coeff=-bend[i]*(angle+visc*da)
        reduction.add(f,j,coeff*gj,high)
        reduction.add(f,k,coeff*gk,high)
        reduction.add(f,l,coeff*gl,high)
        reduction.add(f,r,coeff*gr,high)
        wp.atomic_max(high,3,wp.abs(angle))


@wp.kernel
def move(x:wp.array(dtype=wp.vec3d),v:wp.array(dtype=wp.vec3),f:wp.array(dtype=Any),
         mass:wp.array(dtype=float),dt:float,high:wp.array(dtype=float),limit:float):
    i=wp.tid()
    speed=v[i]+(dt/mass[i])*reduction.read(f,i)
    s=wp.length(speed)
    wp.atomic_max(high,4,s)
    if wp.isfinite(speed) and s<limit:
        v[i]=speed
        x[i]=x[i]+wp.float64(dt)*wp.vec3d(speed)
    else:
        # A failed trajectory is rejected at the next observation, before further scoring.
        high[5]=1.


class Shell:
    def __init__(self,c,sheet,x):
        self.sheet=sheet
        self.c=c
        self.dt=c["dt"]
        self.device=wp.get_device()
        self.x=wp.array(x,dtype=wp.vec3d)
        self.v=wp.zeros(len(x),dtype=wp.vec3)
        self.fixed=c.get("accumulation","float")=="fixed"
        if c.get("accumulation","float") not in ("fixed","float"):
            raise ValueError("Unknown summation")
        if self.fixed:
            reduction.check_terms(sheet,c)
        self.force=wp.zeros(len(x),dtype=wp.vec3l if self.fixed else wp.vec3)
        # Rows carry contact radius, areal density and material index.
        # The final piece is the target (index 0). A single sentinel
        # preserves the original homogeneous path for earlier fixtures.
        material=np.zeros((1,3),dtype=np.float32)
        mass=c["density"]*sheet.area*sheet.mass_fraction
        if "strata" in c:
            strata=c["strata"]
            if (len(strata)<2 or sum(k for k,_,_ in strata)!=len(x) or
                any(k<3 or k!=int(k) or not 0.<r<=c["radius"] or not rho>0. for k,r,rho in strata)):
                raise ValueError("Missing or inconsistent layer definition")
            material=np.concatenate([np.tile([r,rho,len(strata)-1-j],(k,1))
                         for j,(k,r,rho) in enumerate(strata)])
            if not np.isfinite(material).all() or np.any(np.ptp(material[sheet.triangles,2],axis=1)):
                raise ValueError("Face spans different textiles")
            mass=material[:,1]*sheet.area*sheet.mass_fraction
            if abs(mass.sum()-c["density"]*sheet.area)>1.e-8:
                raise ValueError("Check individual piece masses")
        self.material=wp.array(material,dtype=wp.vec3)
        self.mass=wp.array(mass,dtype=float)
        inv,area=membrane(sheet)
        idx,weight=hinges(sheet)
        self.faces=wp.array(sheet.triangles,dtype=wp.vec3i)
        self.inv=wp.array(inv,dtype=wp.vec4)
        self.area=wp.array(area,dtype=float)
        self.law=wp.vec4(*modulus(c))
        self.hinges=wp.array(idx,dtype=wp.vec4i)
        self.weight=wp.array(c["bend"]*weight,dtype=float)
        self.high=wp.zeros(10,dtype=float)
        self.start=np.copy(x)
        self.clear()

    def clear(self):
        self.x.assign(self.start)
        self.v.zero_()
        self.force.zero_()
        self.high.assign(np.array([0.,0.,1.,0.,0.,0.,0.,0.,0.,0.],dtype=np.float32))

    def internal(self):
        c=self.c
        wp.launch(elastic,max(len(self.faces),len(self.hinges)),inputs=[self.x,self.v,self.force,
            self.faces,self.inv,self.area,self.law,c.get("membrane_time",.000004),c.get("pressure",0.),
            c.get("air",0.),self.hinges,self.weight,c.get("bend_time",.00005),self.high])

    def integrate(self):
        wp.launch(move,len(self.x),inputs=[self.x,self.v,self.force,self.mass,self.dt,self.high,self.c.get("safety_speed",10.)])

    def prepare(self,n,operators):
        """A group reuses all allocation and ends at the original array addresses."""
        self.clock=wp.zeros(1,dtype=int)
        self.operators=tuple(operators)
        def advance(j):
            self.force.zero_()
            self.internal()
            for op in self.operators:
                op.before(self,j)
            self.integrate()
            for op in self.operators:
                op.after(self,j)
            wp.launch(tick,1,inputs=[self.clock])
        def step():
            for i in range(n):
                advance(i)
        def reset():
            self.clear()
            self.clock.zero_()
            for op in self.operators:
                op.reset(self)
        reset()
        advance(0)
        wp.synchronize_device(self.device)
        reset()
        if self.device.is_cuda:
            with wp.ScopedCapture() as graph:
                step()
            self.graph=graph.graph
            self.tick=lambda graph=self.graph:wp.capture_launch(graph)
        else:
            self.tick=step
        if self.x.device!=self.device:
            raise RuntimeError("Device mismatch")

    def positions(self):
        return self.x.numpy().copy()

    def scores(self):
        h=self.high.numpy()
        x=self.positions()
        v=self.v.numpy()
        events=[]
        if self.fixed and h[6]:
            return dict(force_range=True,stop_s=self.clock.numpy()[0]*self.dt),["solver","overflow"]
        if h[5] or not np.isfinite(x).all() or not np.isfinite(v).all() or not np.isfinite(h).all():
            return dict(nonfinite=True,stop_s=self.clock.numpy()[0]*self.dt),["solver"]
        if h[0]>.25 or h[2]<.50:
            events.append("strain")
        speed=np.linalg.norm(v,axis=1)
        metrics=dict(mass_g=1000.*self.mass.numpy().sum(dtype=float),strain=h[0],shear=h[1],
                     area_ratio_min=h[2],hinge_rad=h[3],speed_m_s=h[4],
                     end_speed95_m_s=np.percentile(speed,95),
                     p95_strain=np.percentile(abs(self.sheet.strain(x)),95))
        for op in self.operators:
            op.score(self,metrics,events)
        return metrics,events


@wp.kernel
def tick(clock:wp.array(dtype=int)):
    clock[0]+=1


class Operator:
    def reset(self,shell):
        pass

    def before(self,shell,i):
        pass

    def after(self,shell,i):
        pass

    def score(self,shell,m,events):
        pass
