"""Fixed-drive packaging screen. Millimetres except for the MJCF edit boundary."""
from contextlib import contextmanager
from dataclasses import dataclass
from decimal import Decimal
from math import hypot, isclose
from unittest.mock import patch

from .forward import relocate

NAME = "cxchannel"
LENGTH = 365.
CASE_X = 110.
CASE_Z = 84.
CASE_Y = 62.
TOP = 106.
WIDTH = 50.8
HEIGHT = 25.4
WALL = 1.5875
BELT = (102.,388.,23.,85.,103.)
NOMINAL = {"C":(-57.,84.,50.,60.,24.), "J":(110.,84.,50.,60.,24.),
           "K":(CASE_X,CASE_Z,CASE_Y,WIDTH,HEIGHT)}


@dataclass(frozen=True)
class Box:
    center: tuple[float,...]
    half: tuple[float,...]

    def __post_init__(self):
        if len(self.center)!=3 or len(self.half)!=3 or min(self.half)<=0. or self.center[1]!=0.:
            raise ValueError("Expected a centered envelope")

    def puts(self, geom):
        if geom.get("type")!="box" or geom.get("fromto") is not None:
            raise ValueError("Only edit boxes")
        for attr, values in (("pos",self.center), ("size",self.half)):
            geom.set(attr," ".join(format(x*.001,".12g") for x in values))

    def require(self, geom):
        for attr, values in (("pos",self.center),("size",self.half)):
            actual = [float(x)*1000. for x in geom.get(attr,"").split()]
            if len(actual)!=3 or any(abs(x-y)>1.e-9 for x,y in zip(values,actual)):
                raise ValueError(f"Unexpected {geom.get('name')} {attr}")


def envelopes(name):
    x,z,b,w,h = NOMINAL[name]
    lo,hi,side,floor,roof = BELT
    return dict(yawcase=Box((x,0.,z),(47.,b,39.)),
                fore=Box((LENGTH/2,0.,TOP-h/2),(LENGTH/2,w/2,h/2)),
                beltcase=Box(((lo+hi)/2,0.,(floor+roof)/2),((hi-lo)/2,side,(roof-floor)/2)))


def channel(doc):
    """After the Fable edits, keep guard, drop, riser and actuator masses intact."""
    relocate(doc)
    for side in "ab":
        for label,box in envelopes("J").items():
            geom, = doc.findall(f".//geom[@name='{side}{label}']")
            box.require(geom)
            if label!="beltcase":
                envelopes("K")[label].puts(geom)


@contextmanager
def installed():
    from fable import hardware
    if NAME in hardware.VARIANTS:
        raise ValueError("Hardware name collision")
    with patch.dict(hardware.VARIANTS,{NAME:(*hardware.VARIANTS["flatmixed"],channel)}):
        yield


def section(w,h,t=WALL):
    """Ideal closed section. Excludes holes, fillets, clamps, end plates and seams."""
    if not 0.<2*t<min(w,h):
        raise ValueError("Impossible tube")
    a,b = w-2*t,h-2*t
    return dict(area_mm2=w*h-a*b, kg=(w*h-a*b)*LENGTH*2.7e-6,
                lateral_mm4=(h*w**3-b*a**3)/12, vertical_mm4=(w*h**3-a*b**3)/12)


def fit(name):
    """One side of a symmetric yaw gear pair. Intentional enclosed spaces are explicit."""
    from robot import package, wrist_load
    if name not in ("J","K"):
        raise ValueError("Only the two forward drive placements")
    driven, pinion = wrist_load.TEETH["three"][0]
    if (driven,pinion)!=(44,36):
        raise ValueError("Revisit drive layout")
    # Standard unit addendum, module 1 mm, unshifted. No tooth strength assumption.
    spacing = (driven+pinion)/2
    pinion_r, driven_r = pinion/2+1, driven/2+1
    x,z,b,w,h = NOMINAL[name]
    output = LENGTH-1000.*package.REMOTE
    offset = 1000.*package.YAW_AXLE if name=="J" else 0.
    axle = output+offset
    y = 36. if name=="J" else 40.
    if not isclose(hypot(output-axle,y),spacing,abs_tol=1.e-8):
        raise ValueError("Gear center distance")
    motor = next(v for v in package.servos(remote=True) if v.name=="yawl")
    def shift(v):
        return [1000.*v[0]+LENGTH+offset-1000.*package.YAW_AXLE,1000.*v[1]+y-36.,1000.*v[2]-35.]
    lo,hi = shift(motor.lo),shift(motor.hi)
    # The box around the moving belt may penetrate both ends. Check only the common span.
    _,_,belt_half,belt_low,belt_high = BELT
    dimensions = dict(
        pinion_outer=b-y-pinion_r, wheel_outer=b-driven_r,
        gear_x=min(axle-pinion_r-x+47.,x+47.-axle-pinion_r,
                   output-driven_r-x+47.,x+47.-output-driven_r),
        motor_beam=lo[1]-w/2, motor_outside=b-hi[1],
        motor_x=min(lo[0]-x+47.,x+47.-hi[0]), motor_low=lo[2]-z+39.,
        motor_to_gear=109.-hi[2], gear_beam=109.-TOP, gear_roof=z+39.-117.,
        belt_side=w/2-WALL-belt_half, belt_low=belt_low-TOP+h-WALL,
        belt_high=TOP-WALL-belt_high, beam_yoke=TOP-h-77.)
    return dict(output_mm=output,pinion_mm=[axle,y],motor_lo_mm=lo,motor_hi_mm=hi,
                clear_mm=dimensions,overlaps=sorted(k for k,v in dimensions.items() if v<0.))


def stock():
    """Retain the upper links. Compare only one replacement for the four-link material."""
    d = Decimal
    original = d("2.12")*5
    split = 3*(d("2.12")+d("2.78"))
    previous = section(31.75,31.75)
    proposed = section(WIDTH,HEIGHT)
    return dict(square=previous,rectangular=proposed,
                ratios={k:proposed[k]/previous[k] for k in ("kg","vertical_mm4","lateral_mm4")},
                remainder_mm_each=3*304.8-2*(LENGTH+3),
                assumed_pretax_USD=dict(before=str(original),after=str(split),increment=str(split-original)))
