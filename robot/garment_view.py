"""Bare-table simulation view. Geometry and all readings come from live states."""
import numpy as np

from .sheetfilm import Studio,camera,triangles
from .handview import bodies


def thread(x,ids,n):
    """Show each tensile join as a narrow crossed ribbon, without a fictitious membrane."""
    lo=x[ids]
    hi=x[ids+n]
    v=np.stack((lo,hi),axis=1)
    width=np.array([[.00045,0.,0.],[0.,.00045,0.]])
    left=v[:,None,:,:]-width[None,:,None,:]
    right=v[:,None,:,:]+width[None,:,None,:]
    p=np.concatenate((left,right),axis=2).reshape(-1,3)
    faces=4*np.arange(2*len(ids))[:,None,None]+np.array([[0,1,2],[2,1,3]])
    return triangles(p,faces.reshape(-1,3),(.95,.65,.20))


class Gallery:
    def __init__(self,recorder,world,hand):
        self.capture=recorder
        self.world=world
        self.hand=hand
        self.renderer=Studio(recorder,world)
        self.seen=0

    def frame(self,t,score):
        c=self.world.c
        x=self.world.positions()
        pose=self.hand.poses()
        center=pose[2:4,:3].mean(axis=0)
        origin=.5*(x.max(axis=0)+x.min(axis=0))
        origin[2]=.05
        views=[camera(origin,-130,54,.54),camera(center,-108,10,.145)]
        parts=list(bodies(pose,self.hand.tips))
        if c["sewn"]:
            parts.append(thread(x,score.seam,score.n))
        images=self.renderer.render(x,views,parts,.18)
        clock=round(t/self.world.dt)
        w=score.time
        label="Sewn" if c["sewn"] else "Loose"
        label+=" tee" if c["item"]=="tee" else " pants"
        phase=("Gather" if t<1.87 else "Lift" if t<3.05 else "Hold" if t<w["start"] else
               "Lower" if t<w["release"] else "Open" if t<w["retreat"] else "Withdraw")
        pair=[0.,0.]
        if clock:
            f=self.hand.signals[self.seen:clock].numpy().reshape(-1,2,2,2)
            a=f.sum(axis=1) if c["sewn"] else f[:,1]
            pair=a.min(axis=2).mean(axis=0)
        self.seen=clock
        dz=1000.*(x-score.initial)[:,2].reshape(2,score.n)
        up=np.min([dz[1,ids].max() for ids in score.side])
        low=np.min([dz[0,ids].max() for ids in score.side])
        values=dict(far=pair[0],near=pair[1],up=up,low=low)
        fields=[("Far pair, min","far","N",None),("Near pair, min","near","N",None),
                ("Top crest","up","mm",None),("Bottom crest","low","mm",None)]
        self.capture.composite(images,t,values,fields,label+"   /   "+phase)
