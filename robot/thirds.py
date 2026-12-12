"""Two parallel inward folds. A free rear leaf brings the far third over the near one."""
import math

import numpy as np

from . import cloth, flap
from .machine import Build,DESIGNS,ORANGE,DARK
from .path import Path

H=cloth.HEIGHT
X=.640
Y=.301
PIN=.180
OPEN=.402


def fixture(c,y):
    a=c["axis"]
    offset=c.get("hinge_shift",0.)
    return cloth.table(dict(c,end=X+offset-.0005,board=.217),y)+f"""
      <body name="wing" pos="{X+offset} 0 {H+a}">
        <joint name="fold" type="hinge" axis="0 -1 0" range="0 3.10"
               solreflimit=".006 1" damping=".030" frictionloss=".020"/>
        <geom type="box" name="panel" mass=".245" size="{.1065-offset/2} .217 .006"
              pos="{.107-offset/2} 0 {-a-.006}" friction="{c.get('panel_mu',.55)} .003 .0001"
              priority="1" rgba=".53 .67 .63 1"/>
        <geom type="box" name="bracket" mass=".025" size=".019 .013 .012"
              pos="{PIN-offset} .229 {-a-.006}" rgba="{DARK}"/>
        <body name="pin" pos="{PIN-offset} {Y} {-a-.006}">
          <joint type="hinge" axis="0 1 0" damping=".002" frictionloss=".006"/>
          <geom type="capsule" name="pin" mass=".054" fromto="0 -.070 0 0 .028 0"
                size=".014" friction=".9 .003 .0001" rgba="{ORANGE}"/>
        </body>
      </body>"""


def handle(c,theta,y=Y):
    z=-c["axis"]-.006
    a,b=math.cos(theta),math.sin(theta)
    dx=c.get("hinge_shift",0.)
    return [X+dx+a*(PIN-dx)-z*b,y,H+c["axis"]+(PIN-dx)*b+z*a,0,0,math.pi/2]


def carry(c):
    y=c.get("grip_y",.108)
    z=H+c.get("radius",.005)
    grip=cloth.X+c["inset"]
    end=c["target_x"]
    pitch=c.get("pitch",1.62)
    t=c.get("tempo",1.12)
    rows=[[0,.246,z,0],[1.15,grip,z,0],[1.60,grip,z,0],
          [4.,grip+.060,z+.105,pitch*.52],[5.8,.48,z+.143,pitch],
          [7.65,.541,z+.07,pitch],[9.25,end,H+c["release"],pitch],
          [9.85,end,H+c["release"],pitch],[11.55,.63,H+.083,1.35],
          [13.05,.668,H+.073,.92],[15.35,.64,z+.215,.80],[16.25,.64,z+.215,.80]]
    if c.get("arc"):
        # Follow a semicircle about the desired crease. Keep edge motion
        # tangent to the board during the final approach.
        pivot=c.get("crease",.48)
        arm=pivot-grip
        height=c["arc"]
        rows[3:6]=[[4.,pivot-arm*.68,z+height*.77,pitch*.55],
                   [5.8,pivot,z+height,pitch],
                   [7.65,pivot+arm*.52,z+height*.74,pitch]]
        if c.get("no_sweep"):
            rows[8:]=[[12.,end-.045,z+.212,pitch*.65],[13.,end-.045,z+.212,pitch*.65]]
    if c.get("turnover"):
        pole=math.pi/2
        psi=math.pi
        h=c["arc"]
        rows=[[*r,0.] for r in rows[:4]]+[
              [5.8,.48,z+h,pole,0.],[9.3,.48,z+h,pole,psi],
              [11.1,.559,z+h*.84,1.12,psi],
              [13.2,end,H+c["release"],math.pi-c["turnover"],psi],
              [13.85,end,H+c["release"],math.pi-c["turnover"],psi],
              [16.15,end-.028,H+.188,pole,psi],
              [19.65,end-.028,H+.188,pole,0.],
              [21.75,.64,z+.215,.80,0.],[22.5,.64,z+.215,.80,0.]]
        return Path([[r[0]*t,*r[1:]] for r in rows]),y,1.2*t,1.6*t,13.4*t
    return Path([[r[0]*t,*r[1:]] for r in rows]),y,1.2*t,1.6*t,9.4*t


def edges(values,y):
    if len(values)==3:
        return cloth.poses(values,y)
    x,z,pitch,spin=values
    return [[x,side*y,z,-side*spin,pitch,side*(math.pi/2-spin)] for side in (1,-1)]


class Motion(flap.Motion):
    def __init__(self,c):
        self.c=c
        self.first,self.y,self.close,self.lift,self.release=carry(c)
        q=self.first.duration
        last=edges(self.first.at(q)[0],self.y)
        above=handle(c,0,OPEN)
        above[0]=.78
        above[2]=1.03
        approach=handle(c,0,OPEN)
        pin=handle(c,0)
        reach=q+11.4
        self.arrive=reach+1.9
        self.change=Path([[q,*last[0],*last[1]],[q+5.,*above,.263,-.25,1.03,0,0,0],
                          [reach,*approach,*flap.STOW],[self.arrive,*pin,*flap.STOW]])
        self.start=self.arrive+.65
        self.top=self.start+c.get("swing_time",9.5)
        self.home=self.top+.55+c.get("swing_time",9.5)
        a=c["extent"]
        self.turn=Path([[self.start,0],[self.top,a],[self.top+.55,a],[self.home,0]])
        self.open=self.home+.28
        self.duration=self.open+2.8
        self.press=False
        self.withdraw=Path([[self.open+.48,*pin],[self.open+2.22,*approach],[self.duration,*approach]])

    def command(self,t):
        if t<self.first.duration:
            return edges(self.first.at(t)[0],self.y)
        if self.arrive<=t<self.open:
            return [handle(self.c,self.turn.at(t)[0][0]),flap.STOW]
        return super().command(t)


def build(c):
    program=Motion(c)
    b=Build(DESIGNS[c["design"]],c["dt"],c["contact"],c["seed"] if c.get("variation") else None)
    b.base(list(zip((1,-1),program.command(0))),.042)
    for tag in "ab":
        b.equalities.append(f'<joint joint1="{tag}l" joint2="{tag}r" polycoef="0 1 0 0 0" solref=".003 1" solimp=".94 .99 .001"/>')
    b.bodies.extend((fixture(c,program.y),cloth.fabric(c)))
    xml=b.xml().replace('iterations="35"',f'jacobian="dense" solver="Newton" iterations="{c["iterations"]}"')
    if "integrator" in c:
        if c["integrator"] not in ("Euler","implicitfast","discrete"):
            raise ValueError("unknown integrator")
        xml=xml.replace('integrator="implicitfast"',f'integrator="{c["integrator"]}"')
    if c.get("float_tolerance"):
        xml=xml.replace('tolerance="1e-9"','tolerance="1e-6"')
    if c.get("solver"):
        if c["solver"] not in ("Newton","CG") or c["jac"] not in ("dense","sparse"):
            raise ValueError("unknown solver")
        xml=xml.replace('solver="Newton"',f'solver="{c["solver"]}"').replace('jacobian="dense"',f'jacobian="{c["jac"]}"')
    m,v,xml=b.create(xml)
    return b,m,v,xml,program


def layers(points,nx,ny):
    if (nx-1)%3:
        raise ValueError("mesh must contain both creases")
    return points.reshape(nx,ny,3)[:,:,:2],(nx-1)//3


def primary(points,initial,nx,ny):
    grid,k=layers(points,nx,ny)
    zero=initial.reshape(nx,ny,3)[:,:,:2]
    err=np.linalg.norm(grid[:k]-grid[k+1:2*k+1][::-1],axis=2)*1000
    anchor=np.linalg.norm(grid[k:]-zero[k:],axis=2)*1000
    return dict(fold_mm=np.median(err),p90_mm=np.percentile(err,90),
                stationary_mm=np.median(anchor),across=np.mean(grid[:k,:,0]>np.mean(zero[k,:,0])))


def final(points,after,nx,ny):
    grid,k=layers(points,nx,ny)
    prior=after.reshape(nx,ny,3)[:,:,:2]
    err=np.linalg.norm(grid[2*k+1:]-grid[k:2*k][::-1],axis=2)*1000
    shift=np.linalg.norm(grid[k:2*k+1]-prior[k:2*k+1],axis=2)*1000
    ret=primary(points,after,nx,ny)
    return dict(cross_mm=np.median(err),cross90_mm=np.percentile(err,90),
                shift_mm=np.median(shift),across=np.mean(grid[2*k+1:,:,0]<np.mean(prior[2*k,:,0])),
                retained_mm=ret["fold_mm"],retained90_mm=ret["p90_mm"])
