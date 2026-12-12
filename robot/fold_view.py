"""Fold views from the solver state. A moving second camera observes the nearer hand."""
import numpy as np

from .sheetfilm import Studio,camera
from .handview import bodies


class Gallery:
    def __init__(self,recorder,world,hand):
        self.capture=recorder
        self.world=world
        self.hand=hand
        self.renderer=Studio(recorder,world)
        self.seen=0
        self.signals=np.zeros((round(.05/world.dt),4))

    def frame(self,t,score):
        c=self.world.c
        x=self.world.positions()
        p=self.hand.poses()
        center=p[2:4,:3].mean(axis=0)
        views=[camera([0.,0.,.068],-116,37,.49),camera(center,-95,11,.135)]
        images=self.renderer.render(x,views,bodies(p,self.hand.tips),.55)
        clock=round(t/self.world.dt)
        w=score.time
        wall=t
        t-=w.get("prep",0.)
        transfer="Spread" if c["model"]=="spread" else "Fold"
        phase=("Free drop" if wall<2. and t<0. else "Approach" if t<.68 else "Gather" if t<1.87 else "Lift" if t<3.05 else
               "Span" if t<w["start"] else transfer if t<w["down"] else "Lower" if t<w["release"]
               else "Let go" if t<w["retreat"] else "Withdraw")
        if clock:
            self.signals=self.hand.signals[self.seen:clock].numpy()
        self.seen=clock
        loads=self.signals.reshape(-1,2,2).min(axis=2).mean(axis=0)
        if c["model"]=="stack":
            moving=self.signals[:,4:].reshape(-1,2,2).min(axis=2).mean(axis=0) if clock else [0.,0.]
            receiver=x[:score.n]
            top=x[score.n:]
            delta=np.linalg.norm(score.weights@(top[:,:2]-receiver[:,:2]))*1000
            low=1000*(top[:,2].min()-c["radius"])
            phase=("Gather" if t<1.87 else "Lift" if t<w["carry"] else "Carry" if t<w["crest"] else
                   "Lay down" if t<w["release"] else "Let go" if t<w["retreat"] else "Withdraw")
            vals=dict(first=moving[0],second=moving[1],gap=low,delta=delta)
            fields=[("Far pair, min","first","N",None),("Near pair, min","second","N",None),
                    ("Lowest point","gap","mm",None),("Center gap","delta","mm",None)]
            if c.get("hover"):
                phase="Hover control"
            self.capture.composite(images,wall,vals,fields,c["carry"].title()+"  /  "+phase)
            return
        hem=x[:score.ny]
        far=x[-score.ny:]
        err=np.median(np.linalg.norm(hem[:,:2]-far[:,:2],axis=1))*1000
        vals=dict(first=loads[0],second=loads[1],hem=err,rise=1000*hem[:,2].mean())
        fields=[("Far pair, min","first","N",None),("Near pair, min","second","N",None),
                ("Mean hem z","rise","mm",None),("Edge mismatch","hem","mm",None)]
        if c.get("hover"):
            phase="Hover control"
        self.capture.composite(images,wall,vals,fields,c["gripper"].title()+"  /  "+phase)
