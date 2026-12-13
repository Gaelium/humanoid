"""F39c. Exact tangential disk support function at each grip and slide extreme."""
from dataclasses import dataclass,asdict
from itertools import product
from math import tan,radians
import numpy as np
from .ledger import digest,canonical

SOURCE="b9445d5ada1b19ec0d3fd1e702a78f45a77b638024a7eed786a6e4b256ee50fc"
NORMAL=36.
TOOTH=99.65
AXIS=11.10
BASE=108.4
RAIL=100.
STROKE=54.
SIGNS=np.array(list(product((-1.,1.),repeat=5)))


@dataclass(frozen=True)
class Guide:
    height:float
    width:float
    longest:float
    rail_width:float
    static_N:int
    roll_Nm:float
    pitch_Nm:float
    block_g:int
    rail_g_m:int

    @property
    def scale(self):
        return np.array([self.static_N,self.static_N,self.pitch_Nm,self.roll_Nm,self.pitch_Nm])

    @property
    def offset(self):
        return (self.width+1.)/2.

    def package(self):
        return dict(moving_g=self.block_g,rail_g=self.rail_g_m*.001*RAIL,
                    combined_g=2*(self.block_g+self.rail_g_m*.001*RAIL),
                    end_mm=(RAIL-self.longest-STROKE)*.5,edge_mm=26.-self.offset-.5*self.width,
                    axle_mm=self.offset-.5*self.rail_width-3.,
                    web_mm=126.-BASE-self.height-3.,reach_mm=BASE+self.height+3.)


DATA={"MGN7C":Guide(8.,17.,23.1,7.,1240,4.70,2.84,10,220),
      "MGN7H":Guide(8.,17.,31.4,7.,1960,7.64,4.80,15,220),
      "MGN9C":Guide(10.,20.,29.9,9.,2550,11.76,7.35,16,380),
      "MGN9H":Guide(10.,20.,40.9,9.,4020,19.60,18.62,26,380),
      "MGN12C":Guide(13.,27.,35.1,12.,3920,25.48,13.72,34,650),
      "MGN12H":Guide(13.,27.,45.8,12.,5880,38.22,36.26,54,650),
      "MGW7C":Guide(9.,25.,32.2,14.,2060,15.70,7.14,20,510),
      "MGW7H":Guide(9.,25.,42.,14.,3140,23.45,15.53,29,510)}


def corners(step):
    # x and z are skin positions. z reflects with the finger. Coordinates in mm.
    for x,z in product((126.,170. if step else 176.),(-52.,52.)):
        yield x,z
    if step:
        yield from product((170.,176.),(-22.,22.))


def components(guide,step):
    # Express both jaws in the frame of the positive-y finger by a half-turn
    # about X. This reverses the offset of the pinion for the second jaw.
    coords=np.array([(side,q,x,z,dy) for side,q,dy in product((-1.,1.),(0.,STROKE),(-3.,3.))
                     for x,z in corners(step)])
    side,q,x,z,dy=coords.T
    y=q+25.-STROKE*.5
    p=BASE+guide.height*.5
    h=guide.offset
    grip=np.column_stack((x-p,q-y,z+h))*.001
    mesh=np.column_stack((np.full_like(x,TOOTH-p),side*AXIS+dy-y,np.full_like(x,h-10.)))*.001
    F=np.array([0.,NORMAL,0.])
    R=np.array([0.,-NORMAL,-NORMAL*tan(radians(20.))])
    def form(total,moment):
        return np.column_stack((np.full_like(x,total[0]),np.full_like(x,total[2]),moment))
    n=form(F+R,np.cross(grip,F)+np.cross(mesh,R))
    # Unit tangents are forces in N, to be multiplied by the allowable disk radius.
    a=np.array([1.,0.,0.])
    b=np.array([0.,0.,1.])
    return coords,n,form(a,np.cross(grip,a)),form(b,np.cross(grip,b))


def worst(guide,step,ratio):
    coords,n,a,b=components(guide,step)
    signs=SIGNS/guide.scale
    dot=(n@signs.T)
    u,v=a@signs.T,b@signs.T
    radius=NORMAL*ratio
    use=dot+radius*np.hypot(u,v)
    i,j=np.unravel_index(np.argmax(use),use.shape)
    d=np.array([u[i,j],v[i,j]])
    direction=d/max(np.linalg.norm(d),1.e-30)
    load=n[i]+radius*(a[i]*direction[0]+b[i]*direction[1])
    value=abs(load/guide.scale).sum()
    assert abs(value-use[i,j])<1.e-12
    peak=(np.abs(n)+radius*np.hypot(a,b)).max(axis=0)
    assert np.all(np.abs(load)<=peak+1.e-10)
    return dict(positions=len(coords),vertex=coords[i],tangent_N=radius*direction,
                reaction=load,peak=peak,use=value,factor=1./value,
                individual=1./np.max(peak/guide.scale),impact=bool(3.*value<=1.))


def solve(c,row,capture=None):
    guide=DATA[c["guide"]]
    m=guide.package()
    m.update(worst(guide,c["face"]=="step",c["tangent"]))
    flags=[k for k,fail in (("end",m["end_mm"]<1.),("tab",m["edge_mm"]<4.),
                             ("axle",m["axle_mm"]<=0.),("web",m["web_mm"]<4.),
                             ("static",m["factor"]<2.)) if fail]
    m["old_web"]=m["web_mm"]>=11.
    spec=dict(guide=asdict(guide),source=SOURCE,load=NORMAL,x=TOOTH,shaft=AXIS,base=BASE)
    row.update(metrics=m,outcome="fail" if flags else "pass",events=flags,
               cause="mechanical" if flags else "none",assets_sha256=digest(canonical(spec).encode()))
