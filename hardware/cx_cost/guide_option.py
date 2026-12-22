"""Hand study. Static guide reactions with the G7 load disk and a separate R2 bound.

All coordinates in mm, forces in N, moments in N m. Retain the
original design and mounting cutouts in the robot and printable jig.
"""
from dataclasses import dataclass
from itertools import product
import json
from math import hypot, radians, tan

import numpy as np

from robot import jaw_guide
from . import hand_fit


@dataclass(frozen=True)
class Variant:
    name: str
    center: float
    track: float
    length: float
    width: float
    height: float
    static: float
    roll: float
    pitch: float
    block_g: float
    rail_g_m: float
    rail_start: float

    @property
    def scale(self):
        return np.array([self.static,self.static,self.pitch,self.roll,self.pitch])


# HIWIN MGN9H, SCHNEEBERGER MINI-X table 7. Same nominal system height and width.
ORIGINAL = Variant("MGN9H",-2.,10.5,40.9,20.,10.,4020.,19.6,18.62,26.,380.,-25.)
OPTION = Variant("MNNXL9",-7.,10.8,50.,20.,10.,5270.,24.5,35.1,40.,309.,-40.)
F, T = 36., .85*36.
SIGNS = np.array(list(product((-1.,1.),repeat=5)))
MOUNTS = tuple((i*20.-32.5,-OPTION.track) for i in range(6))
FASTEN = tuple((y+OPTION.center,z-OPTION.track)
               for y in (-13.,0.,13.) for z in (-7.5,7.5))


def dimensions(item=OPTION):
    lo = item.center-item.length/2-item.rail_start
    hi = 75.-(54.+item.center+item.length/2)
    return dict(rail_mm=75.-item.rail_start,end_closed_mm=lo,end_open_mm=hi,
                inner_block_gap_mm=2*item.track-item.width,
                block_tab_mm=21.2-item.track-item.width/2,
                outer_rail_web_mm=17.-item.track-4.5,
                edge_at_head_mm=item.track-7.5-.12-2.8,
                guide_pair_g=2*(item.block_g+item.rail_g_m*(75.-item.rail_start)/1000))


def bound(item,heel,nose,*,rounded=False,play=3.,minimum=False):
    """Maximize over every force direction, normalized sign and extreme point.

    For a known face take the support of the tangent disk at fixed normal.
    For the round bypass the unknown surface normal by enclosing the complete
    resultant in a ball. Include both possible directions of rack separation.
    """
    hand_fit.profile(heel,nose)
    if play not in (3.,3.5):
        raise ValueError("Expected the original or protected common slide travel")
    scale = item.scale
    if minimum:
        scale[2:] = scale[2:].min()
    signs = SIGNS / scale
    if rounded:
        points = list(product((182.,184.),(0.,4.),(-nose/2,nose/2)))
        mesh = (-1.,1.)
    else:
        points = [(x,0.,s*z) for s in (-1,1)
                  for x,z in ((126.,heel/2),(170.,heel/2),(184.,nose/2))]
        mesh = (1.,)
    entries = [(s,q,a,x,y,z,t) for s,q,a,t in product((-1.,1.),(0.,54.),(-play,play),mesh)
               for x,y,z in points]
    side,q,shift,x,y,z,radial = np.array(entries).T
    origin = jaw_guide.BASE+.5*item.height
    # Moment of a unit face load, using reaction of the rack on that same slider.
    def column(fx,fy,fz):
        gear_z = -radial*fy*tan(radians(20))
        mx = (y-item.center)*fz-(z+item.track)*fy
        mx += (side*jaw_guide.AXIS+shift-q-item.center)*gear_z+(item.track-10.)*fy
        my = (z+item.track)*fx-(x-origin)*fz-(jaw_guide.TOOTH-origin)*gear_z
        mz = (x-jaw_guide.TOOTH)*fy-(y-item.center)*fx
        return np.column_stack([np.full_like(q,fx),fz+gear_z,mx*.001,my*.001,mz*.001])
    basis = np.stack([column(*u) for u in np.eye(3)],axis=2)
    dot = signs@basis
    if rounded:
        value = hypot(F,T)*np.linalg.norm(dot,axis=-1)
    else:
        value = F*dot[:,:,1]+T*np.hypot(dot[:,:,0],dot[:,:,2])
    i,j = np.unravel_index(value.argmax(),value.shape)
    peak = float(value[i,j])
    return dict(use=peak,factor=1/peak,passes_projection=3*peak <= 1.,
                vertex=list(entries[i]),sign=SIGNS[j].astype(int).tolist())


def results():
    rows = []
    for heel,nose in hand_fit.PROFILES:
        baseline = bound(ORIGINAL,heel,nose)
        native = hand_fit.load(heel,nose)
        if abs(baseline["use"]-native["use"]) > 1.e-12:
            raise ArithmeticError("Original reaction not reproduced")
        rows.append(dict(heel=heel,nose=nose,baseline=baseline,
                         matched=bound(OPTION,heel,nose),
                         protected=bound(OPTION,heel,nose,play=3.5),
                         tip=bound(OPTION,heel,nose,play=3.5,rounded=True),
                         low=bound(OPTION,heel,nose,play=3.5,minimum=True),
                         low_tip=bound(OPTION,heel,nose,play=3.5,rounded=True,minimum=True)))
    return dict(normal_N=F,tangent_N=T,original=dimensions(ORIGINAL),candidate=dimensions(),
                rail_mounts=MOUNTS,carriage_mounts=FASTEN,profiles=rows,
                installed=False,approved=False)


if __name__ == "__main__":
    print(json.dumps(results(),indent=2,allow_nan=False))
