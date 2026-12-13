"""F41a. Additional geometry for the Early passive fit, in mm and rad."""
from math import sin,cos,hypot,asin,copysign
from functools import lru_cache

from robot.hub_cell import CHANNEL,PIN,PITCH,CATALOG,STOPS
from robot import follower_fit as follower
from .strip_spec import channels

STOP=.270
RSTOP=17.
GAP=.0225
WINDOW=RSTOP*sin(STOP)+PIN
BORE=10.4
LID=88.7
FLOOR=94.
BACK=95.55
PIN_END=93.84
TOL=1.e-10
POSES=((0.,0.,0.,0.),(18.,-.003,0.,-1.),(18.,.003,0.,1.),
       (18.,-.1195,0.,1.),(18.,.1195,0.,-1.),(0.,.27,3.5,-1.),
       (54.,-.27,-3.5,1.),(54.,.27,-3.5,-1.),(0.,-.27,3.5,1.))


@lru_cache(maxsize=1)
def tracks():
    picks=tuple(c for c in channels() if c["label"] in ("B","D"))
    assert len(picks)==2
    return tuple(dict(c,offset=c["radius"]*(1-2*c["track"]),end=c["end"]+GAP,
                      rate=CATALOG[follower.COILS[c["track"]]][2]) for c in picks)


def pose(ch,theta,sign):
    """Pin movement pushes one shoe. The loose spring rests at the outer end."""
    drive=-ch["offset"]*sin(theta)*sign
    face=max(drive+PIN,ch["head"])
    base=face+ch["thickness"]
    start=max(base,ch["end"]-ch["free"])
    return dict(pin=drive,face=face,back=base,start=start,end=ch["end"],
                compression=max(0.,ch["free"]-ch["end"]+start),
                reserve=ch["end"]-start-ch["solid"],free_gap=start-base)


def load(mm):
    """Work at the two slides, computed from spring lengths in the layout."""
    t=abs(mm)/PITCH
    if t>STOP:
        raise ValueError("Reference past nominal stop")
    torque=sum(pose(c,t,s)["compression"]*c["rate"]*c["radius"]*cos(t)
               for c in tracks() for s in (1,-1))
    return copysign(torque/(2.*PITCH),mm)


def track_clearance(ch):
    # The closest point on the orbit to the inside lip lies at the radial line
    # through the lip corner. The closest approach to the recessed floor of
    # the slot occurs at maximum absolute angle.
    r=ch["radius"]
    wall=.5*CHANNEL
    width=follower.WIDTH
    angle=ch["head"]
    inner=ch["inner"]
    neck=hypot(r-inner,angle)
    assert asin(angle/neck)<=STOP
    out=dict(outer=follower.SHELL-hypot(r+wall,ch["end"]),
             bore=min(r-inner,hypot(r-wall,angle))-BORE,
             outer_pin=ch["outer"]-PIN,inner_pin=r-neck-PIN,
             floor_pin=wall-r*(1.-cos(STOP))-PIN,
             stop_wall=r-wall-WINDOW,side_play=CHANNEL-width,
             lip=min(width-wall-inner,width-wall-ch["outer"]),
             axis_play=FLOOR-LID-ch["length"],
             bore_to_shoe=hypot(ch["head"],r-wall)-BORE,
             axial_engagement=PIN_END-(FLOOR-ch["length"]),
             coil_at_stop=pose(ch,STOP,2*ch["track"]-1)["reserve"],
             coil_late=pose(ch,follower.STOP,2*ch["track"]-1)["reserve"],
             coil_old=pose(ch,.300,2*ch["track"]-1)["reserve"])
    assert min(out[k] for k in ("outer","bore","stop_wall","bore_to_shoe"))>=1.
    assert min(out[k] for k in ("inner_pin","outer_pin","floor_pin"))>=.05
    assert min(out["side_play"],out["axis_play"])>=.04 and out["lip"]>=.10
    assert out["axial_engagement"]>0. and out["coil_late"]>0.
    return out


def clearances():
    parts=[track_clearance(c) for c in tracks()]
    assert parts[1]["coil_old"]<0.
    whole=dict(stop_outside=18.8-RSTOP-PIN,stop_inside=RSTOP*cos(STOP)-PIN-14.3,
               stop_rim=follower.SHELL-hypot(18.8,WINDOW),
               web=BACK-FLOOR,bore_to_stop=14.3-BORE,
               track_separation=sum(c["radius"] for c in tracks())-CHANNEL,
               rotation_overrun=RSTOP*sin(STOP+.005)+PIN-WINDOW,
               lid_gap=88.9-LID,pin_floor=FLOOR-PIN_END)
    assert all(x>0. for x in whole.values()) and min(whole["web"],whole["stop_rim"])>=1.
    return dict(tracks=parts,body=whole)
