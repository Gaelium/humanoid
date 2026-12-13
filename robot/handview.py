"""Contact-station cameras. No palm or arm is simulated by this bench model."""
import numpy as np

from .sheetfilm import Studio,camera,block,triangles,PAD
from .fingers import matrix,tilt


def wheel(pose,tip):
    r,h,_=tip.half
    m=64
    u=np.arange(m)*2*np.pi/m
    ring=np.column_stack([r*np.cos(u),np.full(m,h),r*np.sin(u)])
    vertices=np.vstack([ring,ring*[1.,-1.,1.],[0.,h,0.],[0.,-h,0.]])
    x=vertices@matrix(pose).T+pose[:3]
    faces=[]
    marks=[]
    for i in range(m):
        j=(i+1)%m
        # One rotating index stripe. The cylinder axis is the local y axis.
        target=marks if i<3 else faces
        target.extend([(i,j,i+m),(i+m,j,j+m),(2*m,i,j),(2*m+1,j+m,i+m)])
    return [triangles(x,faces,PAD),triangles(x,marks,(.99,.58,.08))]


def bodies(poses,tips):
    shapes=[]
    for p,tip in zip(poses,tips,strict=True):
        if tip.body in ("round","stepped"):
            from .pad_shape import solid,STEP,STRIP
            short=tip.body=="stepped"
            step=getattr(tip,"cutback",STEP)
            if short:
                mid=p[:3]+matrix(p)[:,2]*.5*step
                x,y,z=tip.half
                shapes.append(block((*mid,x,y,z-.5*step),PAD,matrix(p)))
            v,f=solid("round",getattr(tip,"strip_span",STRIP) if short else 2.*tip.half[1],short,step)
            # Wrist coordinates map to the down pointing palm with pitch and roll pi/2.
            points=v[:,[1,2,0]]*[1.,-1.,-1.]
            shapes.append(triangles(points@matrix(p).T+p[:3],f,PAD))
        elif tip.body=="roller":
            shapes.extend(wheel(p,tip))
        elif tip.body in ("fillet","capsule"):
            from .pad_shape import swept_mesh
            v,f=swept_mesh(tip.half)
            shapes.append(triangles(v@matrix(p).T+p[:3],f,PAD))
        else:
            shapes.append(block((*p[:3],*tip.half),(.23,.31,.45),matrix(p)@tilt(tip)))
    return shapes


class Gallery:
    def __init__(self,recorder,world,hand):
        self.capture=recorder
        self.world=world
        self.hand=hand
        self.renderer=Studio(recorder,world)

    def frame(self,t,score):
        c=self.world.c
        x=self.world.positions()
        p=self.hand.poses() if hasattr(self.hand,"poses") else self.world.a.body_q.numpy().astype(float)
        center=p[:,:3].mean(axis=0)
        views=[camera([0.,0.,.032],-116,27,.23),camera(center,-90,8,.09)]
        images=self.renderer.render(x,views,bodies(p,self.hand.tips),.30)
        held=t-score.delay.carry
        phase=("Approach" if t<.52 else "Preload" if t<.68 else "Gather" if t<1.87+score.delay.gather
               else "Pause" if held<1.87 else "Lift" if held<3.05 else "Hold" if held<3.42
               else "Release" if t<4.42+score.delay.retreat else "Retreat")
        clock=round(t/self.world.dt)
        force=np.zeros(2)
        if clock:
            count=round(.05/self.world.dt)
            force=np.mean(self.hand.signals.numpy()[clock-count:clock,-2:],axis=0)
        lift=(x[-score.n:,2]-score.initial[-score.n:,2]).max()*1000
        vals=dict(left=force[0],right=force[1],rise=lift,lower=score.under[0]*1000,
                  separation=p[1,0]-p[0,0],strain=100*self.world.high.numpy()[0 if hasattr(self.hand,"poses") else 2])
        fields=[("Left, 50 ms","left","N",None),("Right, 50 ms","right","N",None),
                ("Top rise","rise","mm",None),("Lower rise","lower","mm",8) if c.get("layers",1)>1
                else ("Peak strain","strain","%",25)]
        heading=c["gripper"].title()
        if "series" in c:
            heading+=f"   /   {c['series']['plant'].upper()}   /   {c['layers']} layer"+("s" if c["layers"]>1 else "")
            vals.update(aperture_mm=1000*(p[1,0]-p[0,0]-sum(tip.support[0] for tip in self.hand.tips)))
        self.capture.composite(images,t,vals,fields,heading+"  /  "+phase)
