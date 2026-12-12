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


def tool(points,diameter,stop=.13,*,footprint=.079,outline=False):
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
    center = np.percentile(face,[2,98],axis=0).mean(axis=0) if outline else np.median(face,axis=0)
    if np.linalg.norm(fit[0]-center)>.028:
        raise Missing("inconsistent")
    return Park(*fit[0],yaw,math.atan(np.linalg.norm(fit[1])),len(pt),residual,pca)


def observe(sensor,m,v,diameter,footprint,*,stop=.13,outline=False,route=None):
    """One extra frame on an unavailable estimate. No additional motion."""
    errors = []
    for _ in range(2):
        try:
            points = sensor.cam.cloud(sensor.read(m,v))
            estimate=tool(points,diameter,stop,footprint=footprint,outline=outline)
            if route is not None:
                form,rise=transition(points)
                route.update(profile=form,step_mm=rise*1000)
            return estimate,errors
        except Missing as error:
            errors.append(str(error))
    return None,errors

def transition(points,seam=.942):
    """Observe both sides of the stored tool in three bands at a marked seam."""
    x,y,z=points.T
    stripes=(abs(y)>.20)&(abs(y)<.52)&(abs(z)<.025)
    def height(a,b):
        values=z[stripes&(x>seam+a)&(x<seam+b)]
        if len(values)<80:
            raise Missing("occluded floor")
        return np.median(values)
    low=height(-.085,-.050)
    mid=height(-.028,-.012)
    top=height(.02,.055)
    rise=top-low
    if abs(rise)<.001:
        return "level",rise
    if .0025<rise<.00465:
        fraction=(mid-low)/rise
        if fraction<.22:
            return "square",rise
        if .32<fraction<.68:
            return "bevel",rise
    raise Missing("unknown step")


def permit(tool,profile):
    return profile in ("level","bevel") or (profile=="square" and tool=="stick")


COUNTER = Camera((1.21,-.14,1.90),(.56,.19,.94),512,384,430.)


@dataclass(frozen=True)
class Worktop:
    surface: float
    post: tuple
    cup: tuple
    clearance: float


def center(points):
    return tuple(np.percentile(points,[2,98],axis=0).mean(axis=0))


def worktop(points,*,height=.165,depth=.61):
    """Locate one cylindrical cup and the cleaning post in the designated work cell."""
    x,y,z=points.T
    table=z[(x>.42)&(x<.82)&(y>.03)&(y<.245)&(abs(z-.90)<.017)]
    if len(table)<1200:
        raise Missing("counter")
    h=float(np.median(table))
    if abs(h-.90)>.010:
        raise Missing("surface height")
    disk=points[(x>.46)&(x<.74)&(y>.22)&(y<.43)&(abs(z-h-.111)<.0036),:2]
    if len(disk)<80:
        raise Missing("cup")
    cup=center(disk)
    r=np.linalg.norm(disk-cup,axis=1)
    if not .027<=np.percentile(r,95)<=.039:
        raise Missing("cup outline")
    cap=points[(x>.24)&(x<.33)&(y>.025)&(y<.112)&(abs(z-h-height-.059)<.0036),:2]
    if len(cap)<30:
        raise Missing("post")
    # The gripper occludes the rear of the 42 mm cap. Estimate its center
    # from the median x of the visible vertical face and its opposing edges.
    side=(x>.24)&(x<.334)&(y>.024)&(y<.114)&(z>h+.046)&(z<h+.166)
    if side.sum()<140:
        raise Missing("post face")
    front=np.median(x[side])
    flat=side&(abs(x-front)<.003)
    post=(float(front-.021),float(np.percentile(y[flat],[4,96]).mean()))
    inside=(x>.29)&(x<.29+depth)&(y>.02)&(y<.35)&(z>h+.016)&(z<h+.20)
    pad=(abs(x-post[0]-.06)<.082)&(abs(y-post[1])<.061)
    obstruction=inside&~pad&(np.hypot(x-cup[0],y-cup[1])>.045)
    if np.count_nonzero(obstruction)>20:
        raise Missing("additional obstacle")
    if abs(cup[0]-.60)>.067 or abs(cup[1]-.328)>.020:
        raise Missing("unsafe detour")
    if math.hypot(post[0]-.285,post[1]-.068)>.02:
        raise Missing("pad outside bay")
    return Worktop(h,post,cup,float(np.percentile(r,95)))


def capture_fit(sensor,m,v,fit):
    errors=[]
    for _ in range(2):
        try:
            return fit(sensor.cam.cloud(sensor.read(m,v))),errors
        except Missing as e:
            errors.append(str(e))
    return None,errors
