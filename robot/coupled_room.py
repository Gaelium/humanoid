"""Project G3 free textile programs onto an external force interface in world axes."""
import math
from dataclasses import dataclass
import numpy as np
import mujoco as mj

from . import home_room,laundry_room as room
from .microgrid import contact_sheet
from .textile import Sheet


def rigid(z,p):
    d=z["room"]
    b=home_room.mobile(z,p)
    b.bodies.extend((home_room.room(d),home_room.furnishing(d)))
    xml=b.xml().replace('material="tile" friction=".05 ',f'material="tile" friction="{d["floor_mu"]} ')
    m,v,xml=b.create(xml)
    if m.nflex:
        raise ValueError("Do not count shell contact twice")
    return b,m,v,xml


def pattern(piece,focus,window=None):
    # Match the full G3b outline. Only the material grid is rounded up,
    # then it is mapped back onto the original, unsmoothed dimensions.
    L,W=piece.size
    n,m=math.ceil(L/.004),math.ceil(W/.004)
    whole=(.004*n,.004*m)
    contact=(-.5*whole[0]+.001,0.)
    if window is not None:
        # Project the same world-space cuff pinch into each material chart.
        co,si=math.cos(piece.yaw),math.sin(piece.yaw)
        dx,dy=np.subtract(window,piece.center)
        contact=((co*dx+si*dy)*whole[0]/L,(co*dy-si*dx)*whole[1]/W)
    g=contact_sheet(dict(size=whole,mesh=(1+n,1+m),center=contact,
                         focus_mm=focus,window_mm=(38,45 if window is not None or piece.kind=="sock" else 135)))
    pts=g.vertices.copy()
    x,y,_=pts.T
    x*=L/whole[0]
    y*=W/whole[1]
    if piece.kind=="sock":
        u=x/L
        rel=np.interp(u,[0.,.14,.47,.63,.74,1.],[.76,.76,.67,1.,.87,.53])
        bias=np.interp(u,[0.,.4,.63,1.],[0.,0.,.115,-.035])
        y[:]=W*bias+(y-W*.5)*rel
    else:
        y-=W*.5
    x-=L*.5
    return Sheet(pts,g.triangles)


def textile(z,focus):
    d=z["room"]
    piece,=room.pieces(d)
    g=pattern(piece,focus)
    co,si=math.cos(piece.yaw),math.sin(piece.yaw)
    start=g.vertices@np.array([[co,si,0.],[-si,co,0.],[0.,0.,1.]])
    start[:,2]=.5*piece.thickness+.00035
    # Shell stays in world orientation with a local origin for precision.
    origin=np.array([piece.center[0]+d["drive"],piece.center[1],d["z"]])
    return piece,g,start,origin


@dataclass
class Stack:
    mass:float
    thickness:float
    height:float
    layers:list
    strata:list


def pile(z,focus):
    d=z["room"]
    parts=room.pieces(d)
    if [a.kind for a in parts]!=["towel","cloth","sock"]:
        raise ValueError("Expected three independent patterns")
    aim=room.touch(d,z["grasp"],z["compression"])[z["grasp"][0]][:2]
    sheets=[pattern(a,focus,aim) for a in parts]
    vertices=[]
    faces=[]
    poses=[]
    strata=[]
    offset=0
    for j,(a,g) in enumerate(zip(parts,sheets,strict=True)):
        # Parallel disjoint rest charts preserve in-plane derivatives. There
        # are no hinges or triangles connecting separate laundry articles.
        vertices.append(g.vertices+[0.,0.,j*.25])
        faces.append(g.triangles+offset)
        offset+=len(g.vertices)
        co,si=math.cos(a.yaw),math.sin(a.yaw)
        x=g.vertices@np.array([[co,si,0.],[-si,co,0.],[0.,0.,1.]])
        x[:,:2]+=np.subtract(a.center,parts[-1].center)
        x[:,2]=a.height+.5*a.thickness+.00035
        poses.append(x)
        strata.append((len(g.vertices),.5*a.thickness,float(a.mass/g.area)))
    joined=Sheet(np.vstack(vertices),np.vstack(faces))
    origin=np.array([parts[-1].center[0]+d["drive"],parts[-1].center[1],d["z"]])
    stack=Stack(sum(a.mass for a in parts),max(a.thickness for a in parts),parts[-1].height,
                [a.__dict__.copy() for a in parts],strata)
    return stack,joined,np.vstack(poses),origin,sheets


class Interface:
    """Two contact wrenches per active arm. Input centroids measured at step start."""
    def __init__(self,m,v,z,origin):
        self.m,self.v=m,v
        self.origin=origin
        self.keys=[arm+side for arm in z["grasp"] for side in "lr"]
        self.ids=[m.geom(k+"pad").id for k in self.keys]
        self.body=m.geom_bodyid[self.ids]
        self.n=len(self.ids)
        self.narrow=np.array([k[0] in z.get("short_end","") for k in self.keys],bool)
        self.profile=np.array([0 if not narrow else -1 if k[1]=="l" else 1
                               for k,narrow in zip(self.keys,self.narrow)],dtype=np.int32)
        self.packet=np.zeros((self.n,6,3))
        self.centers=np.zeros((self.n,3))
        self.velocity=np.zeros(6)
        self.rate=np.zeros_like(v.qvel)
        self.loads=np.zeros_like(v.qfrc_applied)
        self.applied=0.
        self.power_gap=0.

    def measure(self):
        v=self.v
        for j,i in enumerate(self.ids):
            frame=v.site(self.keys[j][0]+"tcp")
            X,Y,Z=frame.xmat.reshape(3,3).T
            # The center of the 44 mm heel sits 7 mm behind the full active box.
            dr=.007*X
            point=v.geom_xpos[i]+dr
            self.centers[j]=point
            mj.mj_objectVelocity(self.m,v,mj.mjtObj.mjOBJ_GEOM,i,self.velocity,0)
            ang=self.velocity[:3]
            speed=self.velocity[3:]+np.cross(ang,dr)
            self.packet[j]=[point-self.origin,Y,-Z,-X,speed,ang]
        return self.packet

    def apply(self,wrench):
        # Apply to the actual sliding bodies, so palm and arm coordinates
        # receive the full force and torque through the dynamic Jacobian.
        self.loads.fill(0.)
        if np.any(wrench):
            for body,point,w in zip(self.body,self.centers,wrench,strict=True):
                mj.mj_applyFT(self.m,self.v,w[0],w[1],point,body,self.loads)
            self.v.qfrc_applied[:]+=self.loads
            p=(wrench*self.packet[:,4:]).sum()
            self.power_gap=max(self.power_gap,abs(self.loads@self.v.qvel-p))
            self.applied+=float(p)*self.m.opt.timestep

    def release(self):
        self.v.qfrc_applied[:]-=self.loads
