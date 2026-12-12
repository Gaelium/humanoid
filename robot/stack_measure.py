"""Common image plane with linearly interpolated upper and lower triangle bounds."""
import numpy as np


def raster(x,faces,origin,shape,pitch):
    low=np.full(shape,np.inf)
    high=np.full(shape,-np.inf)
    grid=(x[:,:2]-origin)/pitch-.5
    for f in faces:
        a,b,c=grid[f]
        b,c=b-a,c-a
        det=b[0]*c[1]-b[1]*c[0]
        if abs(det)<1.e-10:
            continue
        lo=np.maximum(0,np.ceil(grid[f].min(axis=0)-1.e-9).astype(int))
        hi=np.minimum(shape,np.floor(grid[f].max(axis=0)+1.e-9).astype(int)+1)
        if np.any(hi<=lo):
            continue
        region=np.s_[lo[0]:hi[0],lo[1]:hi[1]]
        row=(np.arange(lo[0],hi[0])-a[0])[:,None]
        col=np.arange(lo[1],hi[1])-a[1]
        u=(row*c[1]-col*c[0])/det
        v=(col*b[0]-row*b[1])/det
        inside=(u>=-1.e-9)&(v>=-1.e-9)&(u+v<=1.+1.e-9)
        h=x[f,2]
        z=h[0]+(h[1]-h[0])*u+(h[2]-h[0])*v
        np.minimum(low[region],z,out=low[region],where=inside)
        np.maximum(high[region],z,out=high[region],where=inside)
    return low,high


def overlay(x,triangles,area,pitch):
    """Lowest point on carried material versus highest on the receiver at each pixel."""
    if pitch<=0 or not np.isfinite(x).all() or np.max(np.ptp(x,axis=0))>2.:
        raise ValueError("Invalid stack projection")
    origin=x[:,:2].min(axis=0)
    shape=np.ceil(np.ptp(x[:,:2],axis=0)/pitch).astype(int)
    if np.prod(shape)>6_000_000:
        raise ValueError("Oversize grid")
    first,second=np.split(triangles,2)
    _,bottom=raster(x,first,origin,shape,pitch)
    top,_=raster(x,second,origin,shape,pitch)
    a,b=np.isfinite(top),np.isfinite(bottom)
    both=a&b
    n=np.count_nonzero(both)
    normal=pitch**2/area
    return dict(upper_area=a.sum()*normal,lower_area=b.sum()*normal,
                overlap=n*normal,iou=n/max(1,np.count_nonzero(a|b)),
                ordered=np.count_nonzero(top[both]-bottom[both]>=.0015)/max(1,n))


def register(x,sheet,n):
    a,b=(overlay(x,sheet.triangles,sheet.area*.5,q) for q in (.001,.0005))
    delta=1000*np.linalg.norm(x[n:,:2]-x[:n,:2],axis=1)
    centroid=(2.*sheet.mass_fraction[n:])@(x[n:,:2]-x[:n,:2])
    return dict(**b,raster=max(abs(a[k]-b[k]) for k in b),
                center_mm=1000*np.linalg.norm(centroid),median_mm=np.median(delta),
                p90_mm=np.percentile(delta,90),height_mm=1000*np.ptp(x[:,2]))
