"""F35i. Observe original cloth material in the pair and individual finger frames."""
import numpy as np
from .fingers import distance, matrix, tilt


def shape_error(a,b):
    """Distances left after best proper rigid transform from a to b."""
    x,y=a-a.mean(axis=0),b-b.mean(axis=0)
    u,_,v=np.linalg.svd(x.T@y,full_matrices=False)
    if np.linalg.det(u@v)<0.:
        u[:,-1]*=-1.
    return np.linalg.norm((x@u)@v-y,axis=1)


def chart(x,poses,claws,side):
    out=np.empty_like(x,dtype=float)
    for j,(pose,claw) in enumerate(zip(poses,claws,strict=True)):
        on=side==j
        out[on]=(x[on]-pose[:3])@(matrix(pose)@tilt(claw))
    return out


def distance_to_side(x,poses,claws,side):
    return np.choose(side,[distance(x,p,k) for p,k in zip(poses,claws,strict=True)])


def normal(x,poses,claws,side,h=2.e-6):
    def d(x):
        return distance_to_side(x,poses,claws,side)
    gradient=np.stack([(d(x+e)-d(x-e))/(2*h) for e in h*np.eye(3)],axis=1)
    n=chart(gradient,poses,claws,side)-chart(np.zeros_like(x),poses,claws,side)
    size=np.linalg.norm(n,axis=1)
    valid=(size>.95)&(size<1.05)
    return n/np.maximum(size[:,None],1.e-12),valid


def q90(y):
    return np.percentile(y,90)*1000.


class Patch:
    def __init__(self,x,p,claws,r):
        self.claws=claws
        self.limit=r+.002
        d=np.stack([distance(x,pose,k) for pose,k in zip(p,claws,strict=True)])
        self.ids=np.flatnonzero(d.min(axis=0)<self.limit)
        self.side=d[:,self.ids].argmin(axis=0)
        self.stayed=np.ones(len(self.ids),dtype=bool)
        a=x[self.ids]
        self.start=a-p[:,:3].mean(axis=0)
        self.local=chart(a,p,claws,self.side)
        self.normal,self.valid=normal(a,p,claws,self.side)
        self.trace=[]

    def add(self,x,p):
        if not self.ids.size:
            return
        a=x[self.ids]
        y=a-p[:,:3].mean(axis=0)
        offset=y-self.start
        local=chart(a,p,self.claws,self.side)-self.local
        along=(local*self.normal).sum(axis=1)
        tangent=local-self.normal*along[:,None]
        in_skin=distance_to_side(a,p,self.claws,self.side)<self.limit
        self.stayed&=in_skin
        keep=self.valid
        near=self.stayed&keep
        slide=np.linalg.norm(tangent,axis=1)
        self.trace.append([q90(np.linalg.norm(offset,axis=1)),1000.*np.linalg.norm(offset.mean(axis=0)),
                           q90(shape_error(self.start,y)),q90(np.linalg.norm(local,axis=1)),
                           q90(slide[keep]) if np.any(keep) else None,
                           q90(np.abs(along[keep])) if np.any(keep) else None,
                           int(in_skin.sum()),int(self.stayed.sum()),
                           q90(slide[near]) if np.any(near) else None])

    def result(self):
        return dict(count=int(self.ids.size),normals=int(self.valid.sum()),trace=self.trace,
                    ids=self.ids,side=self.side)


class Track:
    """Fixed 10 ms cadence in the moving pair, no access to the integration state."""
    def __init__(self):
        self.hands=[]
        self.time=[]

    def sample(self,score,t,x,p):
        if not 2.08-1.e-8<=t<=3.35+1.e-8:
            return
        if not np.isclose(2.08+len(self.time)*.01,t,atol=1.e-8,rtol=0.):
            raise ValueError("Missing lift sample")
        x,p=np.asarray(x),np.asarray(p)
        self.time.append(t)
        for j in range(2):
            pair=p[2*j:2*j+2]
            if len(self.time)==1:
                k=Patch(x,pair,score.tips[2*j:2*j+2],score.c["radius"])
                if not np.array_equal(k.ids,score.patch[j]):
                    raise ValueError("Anchor differs")
                self.hands.append(k)
            self.hands[j].add(x,pair)

    def finish(self,m,events):
        hands=[p.result() for p in self.hands]
        discrepancy=[]
        for row,target in zip(hands,m["tracking_mm"],strict=True):
            shift=max((v[0] for v in row["trace"]),default=0.)
            discrepancy.append(abs(shift-target))
        if max(discrepancy)>.001 or len(self.time)!=128:
            events.append("patch_observer")
        m["lift_patch"]=dict(time_s=self.time,hands=hands,error_mm=discrepancy)
