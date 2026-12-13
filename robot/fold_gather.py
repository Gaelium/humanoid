"""Read-only measurements at each hand during an edge gather and initial lift."""
import numpy as np

from .pad_shape import STRIP

# Times in hundredths of a second, on the existing cloth/pose observation clock.
TIMES=(120,140,155,160,168,175,187,195,208,220,240)


class Gather:
    def __init__(self,c,score):
        if (c["model"]!="fold_free" or c["task"]!="half" or c["gripper"]!="stepped"
                or c["layers"]!=1 or c.get("hover") or c.get("yaw")):
            raise ValueError("Need two opposed stepped hands on a flat sheet")
        self.ny=c["mesh"][1]
        self.band=c.get("strip_span",STRIP)
        self.step=round(.01/c["dt"])
        if abs(self.step*c["dt"]-.01)>1.e-10:
            raise ValueError("Clock must divide the sampling interval")
        self.base=score.x0[:,2].min()
        self.radii=[tip.support[0] for tip in score.tips]
        self.data=[]

    def observe(self,count,x,pose):
        if count not in TIMES:
            return
        if count!=TIMES[len(self.data)]:
            raise ValueError("Skipped a measurement")
        pairs=[]
        for i in (0,2):
            a,b=pose[i:i+2,:3]
            y=(a[1]+b[1])*.5
            x0,x1=a[0],b[0]
            span=np.abs(x[:,1]-y)<=.5*self.band
            selected=np.flatnonzero(span&(x[:,0]>=x0)&(x[:,0]<=x1))
            # The near material edge can lie outside the band after a loss.
            edge=x[:self.ny][span[:self.ny]]
            m=dict(gap_mm=1000*(x1-x0-sum(self.radii[i:i+2])),
                   center_mm=500*(x0+x1),points=len(selected),
                   ridge_mm=1000*(x[selected,2].max()-self.base) if len(selected) else None,
                   edge_mm=1000*(np.median(edge[:,0])-.5*(x0+x1)) if len(edge) else None,
                   edge_rise_mm=1000*(np.median(edge[:,2])-self.base) if len(edge) else None)
            pairs.append(m)
        self.data.append(dict(centisecond=count,pairs=pairs))

    def record(self,signals):
        if len(self.data)!=len(TIMES) or signals.ndim!=2 or signals.shape[1]!=4:
            raise ValueError("Incomplete gathering record")
        for d in self.data:
            last=d["centisecond"]*self.step
            data=signals[last-5*self.step:last]
            if len(data)!=5*self.step or not np.isfinite(data).all():
                raise ValueError("Need an unbroken 50 ms window")
            for j,m in enumerate(d["pairs"]):
                bilateral=data[:,2*j:2*j+2].min(axis=1)
                m.update(min_N=bilateral.min(),mean_N=bilateral.mean(),
                         contact_fraction=np.mean(bilateral>=.05))
        return self.data
