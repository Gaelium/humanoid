"""Pad mass closure in mm, cm³ and g. Wrap the faces and leading arc only."""
from math import pi
from robot.pad_shape import HALF,RADIUS,step_length,half_span

PETG=1.25
SILICONE=1.18
END=1000.*HALF[0]
R=1000.*RADIUS
HEEL=2000.*HALF[2]
TOTAL_G=65.


def sections(cutback_mm,width_mm,thickness=0.):
    """Heel and leading extension meet at the same plane. Both stay symmetric."""
    step=1000.*step_length(cutback_mm/1000.)
    w=2000.*half_span(width_mm/1000.)
    r=R-thickness
    if not 0.<r<=R:
        raise ValueError("Thickness must leave an inner core")
    front=END-step
    straight=step-R
    a=(2.*END-step)*HEEL
    b=straight*w
    volumes=(2.*r*a,2.*r*b,.5*pi*r*r*w)
    centers=(front-(2.*END-step)*.5,front+.5*straight,END-R+4.*r/(3.*pi))
    volume=sum(volumes)
    moment=sum(x*v for x,v in zip(centers,volumes,strict=True))
    return dict(total=volume*.001,first=moment*.001,heel=volumes[0]*.001,
                tip=sum(volumes[1:])*.001,flat=a+b,wrap=2.*(a+b)+pi*r*w)


def check(cutback,width,thickness=1.,hardware_g=4.,hardware_x=-14.):
    gross=sections(cutback,width)
    core=sections(cutback,width,thickness)
    skin_g=SILICONE*(gross["total"]-core["total"])
    polymer_g=TOTAL_G-skin_g-hardware_g
    fraction=polymer_g/(PETG*core["total"])
    if not 0.<fraction<=1. or hardware_g<0. or not -END<=hardware_x<=END-cutback:
        raise ValueError("Pad budget cannot be closed")
    center=(polymer_g*core["first"]/core["total"]+SILICONE*(gross["first"]-core["first"])
            +hardware_g*hardware_x)/TOTAL_G
    expected=gross["first"]/gross["total"]
    return dict(projection_mm=cutback,width_mm=width,layer_mm=thickness,
                exterior_cc=gross["total"],flat_face_mm2=gross["flat"],wrap_mm2=gross["wrap"],
                tip_cc=gross["tip"],uniform_tip_g=TOTAL_G*gross["tip"]/gross["total"],
                silicone_g=skin_g,core_space_cc=core["total"],fasteners_g=hardware_g,
                polymer_g=polymer_g,solid_fraction=fraction,uniform_center_mm=expected,
                layered_center_mm=center,shift_mm=center-expected)
