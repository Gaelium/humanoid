"""Diagnostic of grip support. Never used in the jaw loop."""
import mujoco as mj
import numpy as np


class Support:
    def __init__(self,m,v,tube):
        self.m,self.v=m,v
        self.tube=tube
        self.sides=[m.geom(t+k+"pad").id for t in "ba" for k in "lr"]
        self.groups={p:i for i,p in enumerate(self.sides)}
        self.rows=[]
        self.wrench=np.empty(6)

    def probe(self,t,aliases,targets):
        # Tap actual contact forces immediately before the binary strip sample.
        v=self.v
        hit=np.zeros((2,2))
        for j,(a,b) in enumerate(v.contact.geom):
            for g,o in ((a,b),(b,a)):
                p=aliases.get(g,g)
                if p in self.sides[:2] and o in targets:
                    mj.mj_contactForce(self.m,v,j,self.wrench)
                    hit[self.groups[p],int(o!=self.tube)]+=self.wrench[0]
        return [t,*(1000*v.joint("b"+k).qpos[0] for k in "lr"),*hit.ravel()]

    def sample(self,t,pairs,axis,drift):
        # Pairs correspond to contact indices after normalization to jaw id.
        pos=[[] for _ in self.sides]
        force=np.zeros(4)
        noses=np.zeros(4)
        for j,(a,b) in enumerate(pairs):
            if a in self.groups and b==self.tube:
                mj.mj_contactForce(self.m,self.v,j,self.wrench)
                if self.wrench[0]>.05:
                    i=self.groups[a]
                    force[i]+=self.wrench[0]
                    pos[i].append(self.v.contact.pos[j]@axis)
                    if a not in self.v.contact.geom[j]:
                        noses[i]+=self.wrench[0]
        self.rows.append([t,drift,*map(len,pos),*(np.ptp(p) if p else 0. for p in pos),*force,*noses])

    def results(self):
        rows=np.asarray(self.rows)
        # The first 2 s of pitch are common to successful and failed transports.
        t=rows[0,0]
        early=rows[rows[:,0]<t+2.-1.e-8]
        return dict(order=["bl","br","al","ar"],start_s=t,
                    mean_points=early[:,2:6].mean(axis=0),
                    multi_fraction=(early[:,2:6]>1).mean(axis=0),
                    span_mm=early[:,6:10].mean(axis=0)*1000,
                    load_N=early[:,10:14].mean(axis=0),
                    end_N=early[:,14:18].mean(axis=0),
                    drift_mm=early[:,1].max()*1000,peak_N=rows[:,10:14].max(axis=0))
