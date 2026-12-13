"""F39i. Limits of direct normal-force regulation with an ideal controller."""
from itertools import product
from math import radians,sin
import numpy as np

from .jaw_guide import corners
from .hub_cell import STOPS,TOL
from .cell_scale import REQUESTS
from .ledger import digest,canonical

DRAWING="51a7cdd8f7a4f39883541b87b2f12620cf7b10702cf796a8caccce7136830632"
SERVICES=("bench","moving","warm","untared")
RANGES=(5,10)
REJECTION=(0.,.005,.02)
SIGN=np.array(list(product((-1.,1.),repeat=5)))
GRAVITY=9.80665
LEVER=27.   # Four holes at -32, -22, +22, +32 mm.
BEAM=12.7
CENTER=151.
FACE=2.
PLATE=3.
SPACE=.5
OFFSET=FACE+PLATE+SPACE+BEAM/2.
DEPTH=2.*OFFSET-FACE
LOAD=36.
STOP=56.92


def wrench(point,tangent):
    """Grip at [x,0,z]. Moment around the bridge center per N of normal load."""
    x,z=point
    a,b=tangent
    return np.cross([x-CENTER,-OFFSET,z],[a,1.,b])


def geometry(step,ratio):
    """Exact support over all rectangular corners and a disk of shear loads."""
    if not isinstance(step,bool) or not 0.<=ratio<=1.:
        raise ValueError("Unknown pad or tangential ratio")
    pts=np.array(list(corners(step)))
    x,z=pts[:,0]-CENTER,pts[:,1]
    one=np.ones_like(x)
    zero=np.zeros_like(x)
    # (Tx,Tz,Mx + L,My,Mz), with moments divided by the calibration lever.
    c=np.column_stack((zero,zero,1.-z/LEVER,zero,x/LEVER))
    a=np.column_stack((one,zero,zero,z/LEVER,one*OFFSET/LEVER))
    b=np.column_stack((zero,one,-one*OFFSET/LEVER,-x/LEVER,zero))
    u,v=a@SIGN.T,b@SIGN.T
    total=c@SIGN.T+ratio*np.hypot(u,v)
    i,j=np.unravel_index(np.argmax(total),total.shape)
    d=np.array([u[i,j],v[i,j]])
    t=d*ratio/max(np.linalg.norm(d),1.e-30)
    moment=wrench(pts[i],t)
    check=np.abs(t).sum()+np.abs(moment/LEVER+[1.,0.,0.]).sum()
    assert abs(check-total[i,j])<1.e-10
    n=c[:,2:]-[1.,0.,0.]
    arm=LEVER*(abs(n)+ratio*np.hypot(a[:,2:],b[:,2:])).max(axis=0)
    return dict(vertex_mm=pts[i],tangent=t,error_factor=check,
                moment_per_N_mm=arm,rating_factor=max(1.,arm[0]/LEVER))


def errors(capacity,service,sensitivity,step,ratio):
    if capacity not in RANGES or service not in SERVICES or sensitivity not in REJECTION:
        raise ValueError("Unknown sensor or operating point")
    fs=capacity*GRAVITY
    warm=service in ("warm","untared")
    bias=dict(bridge=fs*(3.*.0003+.0005),reference=.02,adc=.01,
              creep=fs*.0005 if warm else 0.,temperature=fs*(.003+.0003)*.5 if warm else 0.,
              gravity=0.,acceleration=0.)
    if service=="untared":
        bias.update(gravity=.065*GRAVITY,acceleration=.065*1.)
    elif service!="bench":
        # Triangle inequality for a mass error and any one-degree attitude error.
        bias.update(gravity=GRAVITY*(.002+2.*.065*sin(radians(.5))),acceleration=.065*.25)
    shape=geometry(step,ratio)
    scale=shape["error_factor"]*sensitivity
    if not 0.<=scale<1.:
        raise ValueError("Cannot bound gain")
    return dict(full_scale_N=fs,bias_N=sum(bias.values()),components_N=bias,
                coupling=scale,**shape)


def interval(m,r):
    # If sensor = (1+e)*actual + b, enclose actual at sensor == request.
    a,B=m["coupling"],m["bias_N"]
    return np.maximum(0.,(r-B)/(1.+a)),(r+B)/(1.-a)


def tolerance(r):
    rel=np.interp(r,STOPS,TOL)
    return r*(1.-rel),np.minimum(LOAD,r*(1.+rel))


def evaluate(c):
    m=errors(c["kg"],c["service"],c["cross"],c["step"],c["ratio"])
    low,high=interval(m,REQUESTS)
    a,b=tolerance(REQUESTS)
    failures=(low<a-1.e-12)|(high>b+1.e-12)
    index=np.searchsorted(REQUESTS,STOPS)
    np.testing.assert_array_equal(REQUESTS[index],STOPS)
    f=m["rating_factor"]
    limits=m["full_scale_N"]/f
    pos=np.argmax(np.maximum(a-low,high-b))
    spare=np.minimum(b*(1.-m["coupling"])-REQUESTS,REQUESTS-a*(1.+m["coupling"]))
    m.update(misses=int(failures.sum()),requests=len(REQUESTS),
             stop_misses=int(failures[index].sum()),stop_range_N=np.column_stack((low[index],high[index])),
             worst_target_N=REQUESTS[pos],least_margin_N=min((low-a).min(),(b-high).min()),
             max_bias_N=spare.min(),max_at_gate_N=LOAD*f,max_at_stop_N=STOP*f,
             capacity_ratio=limits/LOAD,stop_ratio=limits/STOP,assembly_mm=DEPTH,
             excess_mm=DEPTH-16.,gross_bar_g=75.*BEAM**2*2.70/1000.)
    flags=dict(ramp=failures.any(),test_loads=failures[index].any(),force=high.max()>LOAD,
               rating=limits<LOAD,double=limits<2.*LOAD,overtravel=limits<2.*STOP,
               depth=DEPTH>16.,unrated_axes=True,wet_unverified=True)
    return m,[name for name,bad in flags.items() if bad]


def solve(c,row,capture=None):
    m,flags=evaluate(c)
    geometry_id=[DRAWING,LEVER,OFFSET,CENTER,list(corners(c["step"])),DEPTH]
    row.update(metrics=m,events=flags,assets_sha256=digest(canonical(geometry_id).encode()),
               outcome="fail" if flags else "pass",cause="mechanical" if flags else "none")
