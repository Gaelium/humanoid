"""Mass properties for F38z. All sums in g and mm until the MJCF boundary."""
import xml.etree.ElementTree as ET

import numpy as np
from .pad_data import MOMENTS

LEVELS=("solid","wrap","assembly","guard","margin")
# The body of the 155 mm hand spans X=40..88. At the back of the
# 87.2 mm plate the union must include the 25.37 mm rotating envelope.
BOUND=((87.2,-82.,-26.),(121.4,82.,26.))


def validate(c):
    key=c["build_mass"]
    if (key not in LEVELS or c["design"] not in ("packed155","outboard155") or c.get("shoe")!="stepped" or
            c.get("strip_span")!=.064 or c.get("cutback")!=.014 or c.get("jaw_drive")!="series"
            or c["series"].get("face") or set(c.get("center_guides",()))!={"b"}):
        raise ValueError("Mass study requires one 155 mm packed pair, rigid 64 mm tips and a floating B")
    return key


def body(profile,key):
    d=MOMENTS[profile][key]
    return d["g"],np.array(d["mm"]),np.array(d["g_mm2"])


def box(g,mid,half):
    q=np.square(half)
    return (g,np.asarray(mid,dtype=float),np.diag((q.sum()-q)*(g/3.)))


def combine(parts):
    total=sum(x[0] for x in parts)
    center=sum(g*x for g,x,_ in parts)/total
    j=np.zeros((3,3))
    for g,x,m in parts:
        v=x-center
        j+=m+g*((v@v)*np.eye(3)-np.outer(v,v))
    eig=np.linalg.eigvalsh(j)
    if total<=0 or eig[0]<=0. or eig[2]>=eig[0]+eig[1]:
        raise ValueError("Invalid inertia tensor")
    return total,center,j


def moving(level,side):
    s=1 if side==0 else -1
    if level in ("solid","wrap"):
        return combine([body(level,"tip"+str(side)),
                        box(44.+44./6.,[120.,11.*s,0.],[14.,6.,19.])])
    parts=[body("wrap","slide"+str(side))]
    if level=="margin":
        parts.append(box(10.,[124.,8.*s,0.],[8.,6.,15.]))
    return combine(parts)


def stationary(level,factor):
    # Retain the original 200 g balance of the palm. Replace 110 g by
    # two roll envelopes. Move the jaw motor out of the palm estimate.
    hand=[box(200.*factor,[64.,0.,-1.],[24.,80.,24.])]
    for s in (1,-1):
        hand.append(box(55.*factor,[68.,51.5*s,0.],[19.,22.7,12.4]))
    # The motor rotor is still simulated with its own inertia, centered
    # at X=97. Avoid counting the rotor mass and intrinsic tensor twice.
    drive=[body("wrap","fixed"),(-5.,np.array([97.,0.,0.]),-np.diag([250.,200.,200.]))]
    if level=="margin":
        drive.append(box(75.,[100.,0.,0.],[15.,60.,20.]))
    return hand,drive


def fmt(a):
    return " ".join(f"{v:.16g}" for v in a)


def inertia(node,metric):
    if node is None or node.find("inertial") is not None:
        raise ValueError("Expected geometry-based inertia")
    g,x,j=metric
    full=j[(0,1,2,0,0,1),(0,1,2,1,2,2)]
    node.insert(0,ET.Element("inertial",mass=f"{g*.001:.16g}",pos=fmt(x*.001),fullinertia=fmt(full*1.e-9)))


def install(xml,level):
    """Leave contact primitives and the seeded draw unchanged up to the guard comparison."""
    root=ET.fromstring(xml)
    for tag in "ab":
        wrist=root.find(f".//body[@name='{tag}wrist']")
        for side,key in enumerate("lr"):
            finger=wrist.find(f".//body[@name='{tag}{key}finger']")
            if finger is None or finger.find("body") is not None:
                raise ValueError("Fingers must carry rigid shoes")
            inertia(finger,moving(level,side))
        if level in ("solid","wrap"):
            continue
        slider=tag=="b"
        palm=wrist.find(f"geom[@name='{tag}palm']")
        ratio=float(palm.get("mass"))/.365
        hand,drive=stationary(level,ratio)
        inertia(wrist,combine(hand if slider else hand+drive))
        if slider:
            guide=wrist.find("body[@name='bsled']")
            inertia(guide,combine(drive))
        if level in ("guard","margin"):
            name="bguide" if slider else "acarrier"
            geom=wrist.find(f".//geom[@name='{name}']")
            lo,hi=np.asarray(BOUND)*.001
            geom.set("pos",fmt(.5*(lo+hi)))
            geom.set("size",fmt(.5*(hi-lo)))
    return ET.tostring(root,encoding="unicode")
