"""Coupon geometry. Coordinates are meters, loads newtons, pressure N/m²."""
import numpy as np
from PIL import Image,ImageDraw


def normalized_edge(v,axis,width):
    # Distribute a line load using the tributary half-spans on adjacent elements.
    a,b=v[:,axis].min(),v[:,axis].max()
    mask=np.isclose(v[:,axis],a)
    d=1-axis
    lo,hi=v[:,d].min(),v[:,d].max()
    width=hi-lo if width is None else width
    if not 0<width<=hi-lo+1e-8:
        raise ValueError("Clamp width outside specimen")
    center=.5*(lo+hi)
    step=(hi-lo)/(mask.sum()-1)
    w=np.maximum(0.,np.minimum(center+.5*width,v[:,d]+.5*step)-
                 np.maximum(center-.5*width,v[:,d]-.5*step))
    w[w<1.e-12]=0.
    return w*mask/width,w*np.isclose(v[:,axis],b)/width


def clamp(vertices,kind,width=None):
    """Weights for equal opposite tractions and displacement readout."""
    v=np.asarray(vertices,dtype=float)
    u=v[:,:2]
    if kind in ("short","long"):
        axis=int(kind=="long")
        if (np.ptp(u[:,0])>=np.ptp(u[:,1])):
            raise ValueError("First material axis must be short")
        l,r=normalized_edge(u,axis,width)
    elif kind=="bias":
        if width is None or not 0<width<min(np.ptp(u,axis=0)):
            raise ValueError("Bias clamp needs a finite corner width")
        # Equal-weight triangular clamp at each corner.
        l=(np.sum(u-u.min(axis=0),axis=1)<=width+1e-8).astype(float)
        r=(np.sum(u.max(axis=0)-u,axis=1)<=width+1e-8).astype(float)
        l/=l.sum()
        r/=r.sum()
    else:
        raise ValueError(kind)
    np.testing.assert_allclose([l.sum(),r.sum()],[1.,1.],atol=1e-7)
    vec=(r-l)@v
    span=np.linalg.norm(vec)
    return (r-l),vec/span,span


def footprint(x,triangles,pitch=.00025):
    """Rasterize the union of projected triangles. Count a folded pixel only once."""
    v=np.asarray(x)[:,:2]
    dimensions=np.ptp(v,axis=0)
    if not np.isfinite(dimensions).all() or 0.>=pitch or max(dimensions)/pitch>6500:
        raise ValueError("Out of bounds projection")
    grid=np.rint((v-v.min(axis=0))/pitch).astype(int)
    im=Image.new("1",tuple(int(i+1) for i in grid.max(axis=0)))
    fill=ImageDraw.Draw(im)
    for tri in grid[triangles]:
        fill.polygon(tri.ravel().tolist(),1)
    return int(np.count_nonzero(np.asarray(im)))*pitch**2


def drape(x,sheet,plate_radius):
    disk=np.pi*plate_radius**2
    if disk>=sheet.area:
        raise ValueError("Support larger than specimen")
    a,b=[footprint(x,sheet.triangles,h) for h in (.0005,.00025)]
    return dict(area_m2=b,plate_m2=disk,drape=(b-disk)/(sheet.area-disk),raster_error=abs(a-b)/(sheet.area-disk))


def sliding_window(t,travel,ramp,end,threshold=.020):
    """First sustained speed above threshold using 50 ms centered differences."""
    if len(t)<6 or not np.allclose(np.diff(t),t[1]-t[0]):
        raise ValueError("Expected uniform tilt samples")
    lag=max(1,round(.05/(t[1]-t[0])))
    v=(travel[lag:]-travel[:-lag])/(t[lag:]-t[:-lag])
    tc=.5*(t[lag:]+t[:-lag])
    hits=np.where(np.convolve((v>threshold).astype(int),np.ones(3,dtype=int),"valid")==3)[0]
    angle=None if not len(hits) else min(1.,tc[hits[0]]/ramp)*end
    return dict(angle_deg=None if angle is None else np.rad2deg(angle),
                apparent_mu=None if angle is None else np.tan(angle),peak_m_s=v.max())
