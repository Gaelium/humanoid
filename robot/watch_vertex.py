"""A bounded GPU side channel. No state or force is written back to the shell."""
from typing import Any
import numpy as np
import warp as wp
from . import reduction
from .rejection import Record
from .work_trace import WINDOW,neighborhood,summary


@wp.kernel
def sample(clock:wp.array(dtype=int),start:int,dt:float,ids:wp.array(dtype=int),
           x:wp.array(dtype=wp.vec3d),v:wp.array(dtype=wp.vec3),m:wp.array(dtype=float),
           force:wp.array(dtype=Any),part:wp.array2d(dtype=wp.vec3),
           point:wp.array2d(dtype=wp.vec3),velocity:wp.array2d(dtype=wp.vec3),
           fields:wp.array2d(dtype=wp.vec3),stamp:wp.array(dtype=int)):
    j=clock[0]-start
    if j>=0 and j<point.shape[0]:
        k=wp.tid()
        i=ids[k]
        total=reduction.read(force,i)
        point[j,k]=wp.vec3(x[i])
        if j==0:
            velocity[0,k]=v[i]
        velocity[j+1,k]=v[i]+(dt/m[i])*total
        if k==0:
            stamp[j]=clock[0]
            fields[j,0]=part[0,i]
            fields[j,1]=part[1,i]-part[0,i]
            fields[j,2]=part[2,i]-part[1,i]
            fields[j,3]=total-part[2,i]


class Watch(Record):
    def __init__(self,s):
        super().__init__(s)
        self.start,end=[round(t/s.dt) for t in WINDOW]
        n=end-self.start
        near,tri,hinges=neighborhood(s.c["watch_vertex"],s.faces.numpy(),s.hinges.numpy())
        if n>110_000 or n<53_000:
            raise ValueError("Unregistered window")
        self.tri,self.hinges=tri,hinges
        self.ids=wp.array(near,dtype=int)
        self.points=wp.zeros((n,len(near)),dtype=wp.vec3)
        self.speed=wp.zeros((n+1,len(near)),dtype=wp.vec3)
        self.parts=wp.zeros((n,4),dtype=wp.vec3)
        self.stamp=wp.zeros(n,dtype=int)

    def reset(self,s):
        super().reset(s)
        self.stamp.fill_(-1)

    def before(self,s,i):
        super().before(s,i)
        wp.launch(sample,len(self.ids),inputs=[s.clock,self.start,s.dt,self.ids,s.x,s.v,s.mass,
                  s.force,self.part,self.points,self.speed,self.parts,self.stamp])

    def finish(self,s,m,events):
        super().finish(s,m,events)
        d=m["prediction"]
        ids=self.ids.numpy()
        n=d["step"]-self.start+1
        if d["vertex"]!=ids[0] or not d.get("velocity_rejected") or n<=0 or n>len(self.points):
            events.append("watch_mismatch")
            return
        np.testing.assert_array_equal(self.stamp.numpy()[:n],np.arange(self.start,self.start+n))
        v=self.speed.numpy()[:n+1]
        np.testing.assert_allclose(v[-2:,0],[d["prior_m_s"],d["proposed_m_s"]],rtol=1.e-6,atol=2.e-6)
        m["edge_work"]=summary(ids,s.sheet.vertices[ids],self.tri,self.hinges,s.mass.numpy()[ids],
                               self.start,s.dt,v,self.points.numpy()[:n],self.parts.numpy()[:n])
        m["edge_work"]["buffer_bytes"]=sum(a.size*12 for a in (self.points,self.speed,self.parts))+4*(len(self.stamp)+len(ids))
