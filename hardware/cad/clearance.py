"""Static cold dimensions, tangential seats and swept pin in a fixed drum frame."""
from math import cos,sin,sqrt,hypot
import numpy as np
from .parts import (AXIS,BEARING,CELL,CHANNELS,CLAMP,GAP,LIMIT,PIN,PLUNGER,PX,
                    RSTOP,SHELL,STROKE,WINDOW)
from robot.hub_cell import combinations,Cell


def clearances():
    # Arc endpoints follow sin(theta), cos(theta). Relative to the
    # center, no point of the pin disk is closer than r - PIN.
    # At |y| <= head the throat therefore needs room for the square root
    # bound. Elsewhere the pin sees the full height of the channel.
    dims={}
    worst=Cell(CELL.c,combinations())
    for i,(z,gap,length,neck) in enumerate(CHANNELS):
        r=abs(z)
        head=gap+PIN
        h=r*(1.-cos(LIMIT))
        assert r*sin(LIMIT)>gap>0.
        d=dict(bore_web=hypot(r-2.45,head)-10.4,
               outer_web=SHELL-hypot(r+2.45,head+PLUNGER+length),
               pin_to_throat=sqrt((r-PIN)**2-head**2)-(r-neck),
               pin_to_outer_lip=1.70-PIN,
               pin_to_floor=2.45-h-PIN,
               slide_face=2.40-h,shoe_lip_inner=2.40-neck,
               shoe_lip_outer=2.40-1.70,drive_edge=21.5-r-PIN,
               compressed_reserve=CELL.available[i]-CELL.stroke(10.*LIMIT)[0,i],
               minimum_coil_reserve=min(worst.available[i]-worst.stroke(10.*LIMIT)[:,i]))
        dims.update({f"channel_{i}_{key}":v for key,v in d.items()})
    dims.update(stop_inside=RSTOP*cos(LIMIT)-PIN-14.3,stop_outside=18.8-RSTOP-PIN,
                stop_to_channel=abs(CHANNELS[0][0])-2.45-WINDOW,
                stop_to_bore=14.3-10.4,stop_to_edge=SHELL-hypot(18.8,WINDOW),
                pin_tip=94.-93.84,pin_to_plate=88.9-88.7,spring_to_lid=PX-2.3-88.7,
                spring_to_drum=94.-PX-2.3,spring_to_wall=2.45-2.3,
                shoe_to_wall=2.45-2.40,shoe_to_back=88.96-88.7,shoe_to_floor=94.-93.84,
                drive_to_housing=87.2-86.8,drive_to_housing_side=34.-AXIS-21.5,
                horn_to_front=91.6-91.2,horn_to_wall=10.4-7.-2.9,
                axle_to_head=91.8-91.2,axle_to_bore=5.1-4.,
                axle_to_rails=BEARING.offset-4.5-3.,bearing_to_spine=104.4-103.75,
                rack_to_spine=104.4-103.4,rack_to_drum=95.9-95.55,
                guide_to_tab=21.2-(BEARING.offset+BEARING.width*.5),
                guide_end=(100.-BEARING.longest-STROKE)*.5,seal_to_seal=1.,
                bracket_separation=.24,bracket_web=126.-CLAMP,rail_under_head=3.,
                rail_screw_end=4.-(6.-3.),rail_screw_shank=(3.5-3.)/2.,
                sleeve_to_tab=5.-4.8,sleeve_web=4.8-2.-1.45,
                ear_head_to_rail_plane=108.4-105.25-3.,between_ear_heads=8.-6.,drive_center_web=7.-1.60-3.45,
                roll_side=28.8-24.012-3.5,roll_to_crossbar=14.1-12.4,
                arm_to_motor=12.75-12.362,
                carrier_end_margin=75.-(STROKE+17.))
    assert all(v>0. and np.isfinite(v) for v in dims.values()),dims
    assert abs(WINDOW-RSTOP*sin(LIMIT)-PIN)<1.e-9
    return {k:round(float(v),6) for k,v in dims.items()}
