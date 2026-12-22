"""Gravity-seated manual jaw comparator. All CAD lengths are millimetres.

In print coordinates x opens, y spans the pad and z points out along
the finger. The active portion is (Y, Z, X - 100) in robot coordinates.
The rail lies on z = 0. Mounted slides rest on the 3.2 mm floor.
"""
from math import pi

import cadquery as cq

FLOOR, RAIL = 3.2, 11.
PROFILES = {"broad":(104,64),"slim":(48,48),"wide_seat":(64,48),"medium":(64,64)}
STOPS = {"stop_36":34.,"stop_92":6.}
CLEAR = {"20":.20,"40":.40,"60":.60}
R = 2.
DATUM = 26.
LENGTH = 84.


def box(x0,x1,y0,y1,z0,z1):
    assert x0 < x1 and y0 < y1 and z0 < z1
    return cq.Solid.makeBox(x1-x0,y1-y0,z1-z0,(x0,y0,z0))


def solid(piece):
    item = piece.clean()
    if not item.isValid() or len(item.Solids()) != 1 or item.Volume() <= 0.:
        raise ValueError("Expected one valid closed part")
    return item.Solids()[0]


def across(section,span):
    return section.close().extrude(span).val().translate((0.,span/2.,0.))


def jaw(profile):
    """Print from the flat sled toward the rounded end. No hardware or loose skin."""
    heel,nose = PROFILES[profile]
    # Recess the root 0.8 mm from the contact plane to avoid first-layer interference.
    foot = box(.8,DATUM,-52,52,0,14)
    tab = box(16,DATUM,-16,16,14,23)
    main = across(cq.Workplane("XZ").polyline(
        [(.8,14),(.8,25.2),(0,26),(0,70),(16,70),(16,14)]),heel)
    toe = across(cq.Workplane("XZ").moveTo(0,70).lineTo(4,70).lineTo(4,82)
                 .threePointArc((2,84),(0,82)),nose)
    return solid(foot.fuse(tab,main,toe))


def active_volume(profile):
    heel,nose = PROFILES[profile]
    return 16.*44.*heel + (12.*4.+.5*pi*R*R)*nose


def tray(clearance=.40):
    """Open top, flat floor and full-width end stops. Interchangeable sliders."""
    if clearance not in CLEAR.values():
        raise ValueError("Use a checked lateral clearance")
    outer = box(-82,82,-56,56,0,FLOOR+RAIL)
    q = 52.+clearance
    inside = box(-78,78,-q,q,FLOOR,FLOOR+RAIL+1)
    # The marks indicate the two inner planes at a centered gap, not the sled edges.
    marks = []
    for sign in (-1,1):
        for x in (-52,-46,-18,0,18,46,52):
            span = 2.2 if abs(x)==46 else 3.2
            y = sign*(56.-span/2.)
            marks.append(box(x-.6,x+.6,y-span/2.,y+span/2.,FLOOR+RAIL,FLOOR+RAIL+.6))
    return solid(outer.cut(inside).fuse(*marks))


def spacer(name):
    """Opening limit behind each slider. The center tab lifts out vertically."""
    d = STOPS[name]
    s = box(0,d,-51.4,51.4,0,14)
    if d > 10:
        for y in (-27,27):
            s = s.cut(box(3.2,d-3.2,y-21,y+21,-.1,14.1))
    return solid(s.fuse(box(0,d,-6,6,14,23)))


def coupon():
    """One, two and three dots mark successively looser guide channels."""
    p = box(0,66,0,34,0,3.2)
    x = 3.6
    for i,c in enumerate(CLEAR.values(),1):
        p = p.fuse(box(x-3.6,x,0,34,3.2,14.2))
        # The solid dots sit on the left rail. The channel stays open through both ends.
        for j in range(i):
            p = p.fuse(cq.Solid.makeCylinder(1.1,.6,(x-1.8,7.+5*j,14.2)))
        x += 16.+2.*c+3.6
    return solid(p.fuse(box(x-3.6,66,0,34,3.2,14.2)))


def pieces():
    return {"coupon":coupon(),"key":box(0,16,0,28,0,19),
            **{"tray_"+k:tray(c) for k,c in CLEAR.items()},
            **{"jaw_"+k:jaw(k) for k in PROFILES},
            **{k:spacer(k) for k in STOPS}}


def assembled(parts,gap,profile="broad",clearance="40",stops=True):
    if not 0 <= gap <= 104:
        raise ValueError("Outside the nominal aperture")
    bodies = [("tray",parts["tray_"+clearance])]
    for suffix,sign in (("right",1),("left",-1)):
        def place(shape,x):
            moved = shape.translate((x,0,FLOOR))
            return moved if sign>0 else moved.rotate((0,0,0),(0,0,1),180.)
        bodies.append(("jaw_"+suffix,place(parts["jaw_"+profile],gap/2)))
        if stops and gap in (36,92):
            key = "stop_"+str(int(gap))
            bodies.append((key+"_"+suffix,place(parts[key],78.-STOPS[key])))
    return bodies


PLATES = {"01_coupon":("coupon","key"),
          "02_tray":("tray_40",),"03_broad_pair":("jaw_broad",)*2,
          "04_stop_pairs":("stop_36",)*2+("stop_92",)*2,
          "option_slim_pair":("jaw_slim",)*2,
          "option_wide_seat_pair":("jaw_wide_seat",)*2,
          "option_medium_pair":("jaw_medium",)*2,
          "alternative_tray_20":("tray_20",),"alternative_tray_60":("tray_60",)}
