"""Subsample incident pressure contacts without changing any device reaction."""
import numpy as np
import warp as wp
from .watch_vertex import Watch
from .edge_energy import WINDOW,measure


@wp.kernel
def project(clock:wp.array(dtype=int),start:int,selection:wp.array(dtype=int),
            x:wp.array(dtype=wp.vec3d),v:wp.array(dtype=wp.vec3),
            ids:wp.array(dtype=wp.vec3i),weights:wp.array(dtype=wp.vec3),
            center:wp.array(dtype=wp.vec3d),vel:wp.array(dtype=wp.vec3),
            slip:wp.array2d(dtype=wp.vec3),pos:wp.array3d(dtype=wp.vec3),
            relative:wp.array3d(dtype=wp.vec3),history:wp.array3d(dtype=wp.vec3),
            speed:wp.array2d(dtype=wp.vec3)):
    j=clock[0]-start
    if j>=0 and j<pos.shape[0]:
        i,k=wp.tid()
        t=selection[i]
        a,b,c=ids[t][0],ids[t][1],ids[t][2]
        w=weights[t]
        pos[j,i,k]=w[0]*wp.vec3(x[a]-center[k])+w[1]*wp.vec3(x[b]-center[k])+w[2]*wp.vec3(x[c]-center[k])
        relative[j,i,k]=w[0]*v[a]+w[1]*v[b]+w[2]*v[c]-vel[k]
        history[j,i,k]=slip[t,k]
        if i==0:
            speed[j,k]=vel[k]


class Region(Watch):
    def __init__(self,s,hand):
        super().__init__(s)
        self.hand=hand
        assert all(t.body=="round" and not t.drive for t in hand.tips)
        assert np.all(hand.angle.numpy()==0.) and len(hand.tips)==4
        keys=hand.ids.numpy()
        weighted=(hand.weights.numpy()*(keys==s.c["watch_vertex"])).sum(axis=1)
        sel=np.flatnonzero(weighted>0.)
        assert 1<len(sel)<=12 and np.isin(keys[sel],self.ids.numpy()).all()
        self.coeff=weighted[sel].astype(float)
        self.selection=wp.array(sel,dtype=int)
        self.base,end=[round(a/s.dt) for a in WINDOW]
        self.shape=(len(sel),len(hand.tips))
        self.pos=wp.zeros((end-self.base,*self.shape),dtype=wp.vec3)
        self.relative=wp.zeros_like(self.pos)
        self.history=wp.zeros_like(self.pos)
        self.tip=wp.zeros((end-self.base,len(hand.tips)),dtype=wp.vec3)

    def before(self,s,i):
        super().before(s,i)
        h=self.hand
        wp.launch(project,self.shape,inputs=[s.clock,self.base,self.selection,s.x,s.v,h.ids,h.weights,
                  h.center,h.vel,h.slip,self.pos,self.relative,self.history,self.tip])

    def finish(self,s,m,events):
        super().finish(s,m,events)
        if "edge_work" not in m:
            return
        n=m["prediction"]["step"]-self.base+1
        assert 0<n<=len(self.pos)
        sub=slice(self.base-self.start,self.base-self.start+n)
        sel=self.selection.numpy()
        a=self.ids.numpy()
        h=self.hand
        assert np.all(h.spin.numpy()==0.)
        d=measure(s.c,s.sheet.vertices[a],self.tri,self.hinges,s.mass.numpy()[a].astype(float),
                  sel,self.coeff,h.area.numpy()[sel].astype(float),h.mu.numpy().astype(float),
                  h.half.numpy().astype(float),self.pos.numpy()[:n].astype(float),
                  self.relative.numpy()[:n].astype(float),self.history.numpy()[:n].astype(float),
                  self.tip.numpy()[:n].astype(float),self.points.numpy()[sub].astype(float),
                  self.speed.numpy()[sub].astype(float),self.parts.numpy()[sub,3].astype(float),
                  self.stamp.numpy()[sub])
        d["buffer_bytes"]=len(sel)*4+(self.pos.size*3+self.tip.size)*12
        m["edge_region"]=d
        if not d["valid"]:
            events.append("reconstruction")
