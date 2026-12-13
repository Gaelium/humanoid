"""F36u. Compare static pinching pressure to the integrated contact solution in SI."""
from functools import lru_cache

import numpy as np

from .quadrature import surface
from .textile import rectangle
from .ledger import digest,canonical

R=.008
C=.0015
STIFF=50.e6
SIDE=.16
LIMITS=np.array([.05,.02,.001])
TARGETS=(1.07,2.3,4.50)
WIDTHS=(.044,.104)
YAW=(0.,22.5,45.,-45.)
ORDERS=(1,2,3,4,6)
RULES=[("nodes",o) for o in (*ORDERS,8,12)]+[(k,o) for k in ("centers","orbit") for o in ORDERS]
PHASE=np.stack(np.meshgrid(np.arange(-8,8)/8.,np.arange(-4,4)/4.),axis=-1).reshape(-1,2)


@lru_cache(maxsize=4)
def nodes(n):
    return np.polynomial.legendre.leggauss(n)


def exact(indent,width,n=96):
    if indent==0.:
        return 0.
    if not 0.<indent<C:
        raise ValueError("The plane must stay outside the fingertip")
    h=R+C-indent
    a=np.sqrt((R+C)**2-h*h)
    main=2.*h*((R+C)*np.arcsinh(a/h)-a)*width
    t,w=nodes(n)
    # Sine substitution smooths the boundary of the curved end patch.
    u=(np.pi/2.)*t
    x=a*np.sin(u)
    d=np.hypot(x,h)-R
    b=np.sqrt(np.maximum(0.,C*C-d*d))
    ends=h*d/(R+d)*(C*np.arcsinh(b/d)-b)
    return STIFF*(main+2.*(np.pi*.5)*a*np.dot(w,ends*np.cos(u)))


@lru_cache(maxsize=8)
def depth(target,width):
    lo,hi=0.,C
    for _ in range(48):
        x=.5*(lo+hi)
        if exact(x,width)<target:
            lo=x
        else:
            hi=x
    d=.5*(lo+hi)
    if abs(exact(d,width,192)-target)>1.e-9:
        raise ValueError("Reference integral did not converge")
    return d


@lru_cache(maxsize=2)
def sites(pitch,diagonal,rule,order):
    steps=round(SIDE/pitch)
    assert np.isclose(steps*pitch,SIDE)
    sheet=rectangle((steps+1,steps+1),(SIDE,SIDE),diagonal)
    ids,w,area=surface(sheet,order,rule)
    points=np.einsum(
        "pij,pi->pj",sheet.vertices[ids],w)[:,:2]-SIDE/2.
    assert abs(area.sum()-SIDE**2)<1.e-13 and area.min()>0.
    np.testing.assert_allclose(area@points,[0.,0.],atol=1.e-14)
    share=np.bincount(ids.ravel(),(w*area[:,None]).ravel())/sheet.area
    np.testing.assert_allclose(share,sheet.mass_fraction,rtol=1.e-12,atol=1.e-14)
    moment=(points.T*area)@points/sheet.area
    error=np.abs(moment-np.eye(2)*SIDE**2/12.).max()
    if rule=="orbit" and error>1.e-12:
        raise ArithmeticError("Quadratic integration error")
    checksum=digest(bytes.fromhex(sheet.hash())+points.astype("<f8").tobytes()+area.astype("<f8").tobytes())
    return points,area,steps**2,checksum,error


def per_cell(rule,order):
    return {"nodes":1,"centers":2,"orbit":6}[rule]*order**2


def contact(h,width,x,y,area):
    """Vertical normal component, lateral reaction and pressure centroid on the sheet."""
    r=np.hypot(h,x)
    d=r-R
    dy=np.maximum(0.,np.abs(y)-.5*width)
    sep=np.hypot(d,dy)
    f=STIFF*area*np.maximum(0.,C-sep)/sep
    radial=f*d/r
    z=radial*h
    total=z.sum()
    # The signs here are reactions on the finger at its current center.
    force=np.array([-np.dot(radial,x),-np.dot(f,dy*np.sign(y)),total])
    center=np.array([np.dot(z,x),np.dot(z,y)])/total if total>0. else np.zeros(2)
    return force,center,np.count_nonzero(f)


def evaluate(c):
    pitch=c["pitch_mm"]*.001
    width=c["span_mm"]*.001
    angle=np.deg2rad(c["angle"])
    rot=np.array([[np.cos(angle),-np.sin(angle)],[np.sin(angle),np.cos(angle)]])
    target=c["load_N"]
    d=depth(target,width)
    h=R+C-d
    a=np.sqrt((R+C)**2-h*h)
    points,area,cells,sha,moment=sites(pitch,c["diagonal"],c["rule"],c["order"])
    shifts=(PHASE*pitch)@rot
    coords=points@rot
    # Include every possible active site. No edge of the finite sheet
    # reaches the given footprint, even at the largest requested yaw.
    bound=np.array([a,.5*width+C])
    assert np.all(np.abs(rot)@bound+pitch<SIDE*.5)
    near=np.all(np.abs(coords)<=bound+np.abs(shifts).max(axis=0),axis=1)
    x,y=coords[near].T
    weights=area[near]
    force=[]
    cop=[]
    active=[]
    for dx,dy in shifts:
        hit=(np.abs(x-dx)<=bound[0])&(np.abs(y-dy)<=bound[1])
        result,center,count=contact(h,width,x[hit]-dx,y[hit]-dy,weights[hit])
        force.append(result)
        cop.append(center)
        active.append(count)
    force=np.array(force)
    center=np.array(cop)
    axial=force[:,2]
    ratio=np.abs(axial/target-1.)
    lateral=np.linalg.norm(force[:,:2],axis=1)/target
    distance=np.linalg.norm(center,axis=1)
    values=np.column_stack((ratio,lateral,distance))
    gates=values/LIMITS
    worst=np.unravel_index(np.argmax(gates),gates.shape)
    missing=axial==0.
    bad=(gates>1.).any(axis=1)|missing
    events=[key for key,v in zip(("vertical","lateral","center"),gates.max(axis=0)) if v>1.]
    if missing.any():
        events.append("lost")
    # Undefined centroids at loss are omitted from the centroid bound only.
    # The separate loss and vertical gates still reject the trial.
    m=dict(indent_mm=1000.*d,extent_mm=2000.*a,points=len(area),cells=cells,
           sites_per_cell=per_cell(c["rule"],c["order"]),area_m2=area.sum(),moment_error_um2=1.e12*moment,
           active_min=min(active),active_max=max(active),missed=missing.sum(),failed=bad.sum(),
           passed=len(force)-bad.sum(),phases=len(force),peak=gates.max(),worst_phase=worst[0],
           worst_key=("vertical","lateral","center")[worst[1]],extreme_force_N=force[worst[0]],
           vertical=ratio.max(),lateral=lateral.max(),center_mm=1000.*distance.max(),
           rms=np.sqrt(np.mean(ratio**2)),mean_N=axial.mean(),min_N=axial.min(),max_N=axial.max(),
           line_N=force[64:80])
    return m,events,sha


def solve(c,row,capture=None):
    m,flags,sha=evaluate(c)
    asset=digest(canonical([sha,R,C,STIFF,PHASE.tolist(),LIMITS.tolist()]).encode())
    row.update(metrics=m,events=flags,assets_sha256=asset,
               outcome="fail" if flags else "pass",cause="simulation" if flags else "none")
