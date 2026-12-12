"""A loose overfold spans the whole sheet, with a random lateral offset."""
import numpy as np


def overfold(vertices,c):
    size=c["size"]
    rng=np.random.default_rng(c["seed"])
    angle=np.deg2rad(c["incline"])
    axis=np.array([np.sin(angle),np.cos(angle)])
    u=np.asarray(vertices)[:,:2]-.5*np.asarray(size)
    coord=u@axis
    radius=c.get("curl_radius",.015)
    back=c["overlap"]
    # A flat tail, a half turn, a reverse span, the second turn and a second tail.
    halfturn=np.pi*radius
    a=coord+halfturn+.5*back-rng.uniform(-.027,.027)
    one=np.clip(a,0.,halfturn)
    mid=np.clip(a-halfturn,0.,back)
    two=np.clip(a-halfturn-back,0.,halfturn)
    y=np.minimum(a,0.)+radius*np.sin(one/radius)-mid-radius*np.sin(two/radius)+np.maximum(a-2.*halfturn-back,0.)
    z=radius*(2.-np.cos(one/radius)-np.cos(two/radius))
    if c.get("flip",False):
        z=-z
    xy=u+(y-coord)[:,None]*axis
    xy-=(xy.max(axis=0)+xy.min(axis=0))*.5
    return np.column_stack([xy,c["radius"]+.008+z-z.min()])
