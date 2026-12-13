"""Single calibrated depth camera. Only a range image crosses into the planner."""
from dataclasses import dataclass
from functools import cached_property

import mujoco as mj
import numpy as np


def unit(a):
    return a / np.linalg.norm(a)


@dataclass(frozen=True)
class Camera:
    eye: tuple
    look: tuple
    width: int = 512
    height: int = 384
    f: float = 375.
    up: tuple = (0.,0.,1.)

    @cached_property
    def axes(self):
        z = unit(np.subtract(self.look,self.eye))
        x = unit(np.cross(z,self.up))
        y = np.cross(z,x)
        return np.array([x,y,z])

    @cached_property
    def rays(self):
        v,u = np.indices((self.height,self.width))
        uv = np.c_[u.ravel()+.5-self.width/2, v.ravel()+.5-self.height/2]
        return np.ascontiguousarray(np.c_[uv/self.f,np.ones(len(uv))] @ self.axes)

    def cloud(self,depth):
        """Input uint16 millimetres of optical depth with zero for missing data."""
        depth = np.asarray(depth)
        if depth.shape != (self.height,self.width) or depth.dtype != np.uint16:
            raise ValueError("expect uint16 millimetres at the calibrated resolution")
        d = depth.ravel()
        return np.asarray(self.eye) + self.rays[d>0] * (d[d>0,None]*.001)


class Synthetic:
    """Opaque first returns, pose error fixed per setup, varying dropout and range noise."""
    def __init__(self,camera,seed,*,drop=.055,shift=.0015,rotation=.0007,noise=.0012,blind=0):
        self.cam = camera
        self.rng = np.random.default_rng([seed,153])
        self.origin = np.array(camera.eye)+self.rng.uniform(-shift,shift,3)
        axis = self.rng.uniform(-rotation,rotation,3)
        self.vec = camera.rays + np.cross(axis,camera.rays)
        self.vec /= np.linalg.norm(self.vec,axis=1,keepdims=True)
        self.cos = self.vec @ camera.axes[2]
        self.drop,self.noise,self.blind = drop,noise,blind
        self.count = 0

    def read(self,m,v):
        self.count += 1
        image = np.zeros((self.cam.height,self.cam.width),np.uint16)
        if self.count<=self.blind:
            return image
        n = image.size
        distance = np.empty(n)
        scratch = np.empty(n,np.int32)
        # MuJoCo 4.1 accepts an optional output buffer for surface normals.
        # Pass no buffer. Keep the same origins, ray ordering and cutoff.
        extra=(None,) if mj.mj_version()>=4001000 else ()
        mj.mj_multiRay(m,v,self.origin,self.vec.ravel(),None,1,-1,scratch,distance,*extra,n,3.2)
        depth = distance*self.cos
        good = (depth>.28)&(depth<3.)&(self.rng.random(n)>self.drop)
        z = depth[good]
        image.ravel()[good] = np.rint((z+self.rng.normal(size=len(z))*self.noise*(.5+.5*z*z))*1000)
        return image
