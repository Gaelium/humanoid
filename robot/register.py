"""Depth-only observations at a calibrated tool station. No access to simulator state."""
from dataclasses import dataclass
import math
import numpy as np
from .depth import Camera

FLOOR = Camera((1.81,-1.18,1.24),(.83,0.,.56))


class Missing(ValueError):
    """Insufficient observable support. Hold position and request another image."""


@dataclass(frozen=True)
class Park:
    x: float
    y: float
    yaw: float
    slope: float
    points: int
    residual: float
    pca_yaw: float


def tool(points,diameter,stop=.13,*,footprint=.079):
    """Cylinder and long head axis using broad windows fixed to the work cell."""
    r = diameter*.5
    x,y,z = points.T
    # Leave out pads at both expected grip bands and the floor contact region.
    height = z-.063
    dx = x-.82-height*math.tan(stop)
    inside = ((height>.12)&(height<1.08)&(abs(dx)<.065)&(abs(y)<.065)
              &((height<.315)|((height>.655)&(height<.747))|(height>1.057)))
    if np.count_nonzero(inside)<120:
        raise Missing("shaft")
    pt = points[inside]
    h = pt[:,2]-.063
    if np.ptp(h)<.42:
        raise Missing("span")
    # Visible points cover a semicircle. Initialize near the long axis, then
    # solve four first-order corrections to x,y and both slopes. Huber weights
    # reject sparse depth outliers and the two shaft endcaps.
    a = np.column_stack([np.ones(len(h)),h])
    view = np.subtract(FLOOR.eye[:2],[.82,0])
    xy = pt[:,:2]
    fit = np.linalg.lstsq(a,xy,rcond=None)[0]
    fit[0] -= .77*r*view/np.linalg.norm(view)
    for _ in range(6):
        dr = xy-a@fit
        norm = np.maximum(1e-6,np.linalg.norm(dr,axis=1))
        gradient = dr/norm[:,None]
        jac = np.c_[gradient,gradient*h[:,None]]
        e = norm-r
        w = np.sqrt(.0018/np.maximum(.0018,abs(e)))
        fit += np.linalg.lstsq(jac*w[:,None],e*w,rcond=None)[0].reshape(2,2)
    residual = np.median(abs(e))
    if residual>.004 or abs(np.linalg.norm(fit[1])-math.tan(stop))>.025:
        raise Missing("shape")
    # Use only the top face of the head. At these ranges, retaining side
    # walls biases the principal axis toward the camera.
    valid = (z>.022)&(z<.070)&(abs(y)<.18)&(abs(x-.82)<.112)
    top = points[valid]
    if len(top)<180:
        raise Missing("head")
    face = top[abs(top[:,2]-np.percentile(top[:,2],63))<.0035,:2]
    if len(face)<120:
        raise Missing("plane")
    eig,axes = np.linalg.eigh(np.cov(face.T))
    if eig[-1]<.002 or eig[-1]<1.35*eig[0]:
        raise Missing("outline")
    pca = math.remainder(math.atan2(-axes[0,1],axes[1,1]),math.pi)
    # Perspective sampling biases PCA. Fit the outer rectangle in metric
    # coordinates, using both cutoffs of the known head footprint.
    angles = np.arange(-.35,.351,.0025)
    axis = np.array([np.cos(angles),np.sin(angles)])
    front = (face-fit[0])@axis
    side = (face-fit[0])@np.array([-np.sin(angles),np.cos(angles)])
    excess = np.maximum(0.,np.maximum(abs(front)-footprint,abs(side)-.12))
    cost = np.mean(np.minimum(excess,.01)**2,axis=0)
    yaw = angles[np.argmin(cost)]
    if abs(yaw)>.32:
        raise Missing("heading")
    if np.linalg.norm(fit[0]-np.median(face,axis=0))>.028:
        raise Missing("inconsistent")
    return Park(*fit[0],yaw,math.atan(np.linalg.norm(fit[1])),len(pt),residual,pca)


def observe(sensor,m,v,diameter,footprint,*,stop=.13):
    """One extra frame on an unavailable estimate. No additional motion."""
    errors = []
    for _ in range(2):
        try:
            points = sensor.cam.cloud(sensor.read(m,v))
            return tool(points,diameter,stop,footprint=footprint),errors
        except Missing as error:
            errors.append(str(error))
    return None,errors
