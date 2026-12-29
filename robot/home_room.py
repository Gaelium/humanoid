"""G1 household scenes. Passive rigid items, complete driven Twin, SI units."""
from math import pi,sin,cos,tan

import numpy as np

from .machine import Build,DESIGNS,vec
from . import home_motion as motion
from .home_layout import FURNITURE

ASH=".82 .68 .49 1"
EDGE=".53 .37 .23 1"
CREAM=".88 .87 .8 1"
FOREST=".21 .38 .36 1"
MINT=".42 .66 .60 1"
DARK=".12 .18 .215 1"
BERRY=".72 .195 .126 1"
GOLD=".92 .57 .11 1"
STEEL=".60 .69 .75 1"


def geom(name,typ,center,size,color,mass=None,extra=""):
    if mass is not None:
        extra+=f' mass="{mass:.9g}"'
    return (f'<geom name="{name}" type="{typ}" pos="{vec(center)}" size="{vec(size)}" '
            f'rgba="{color}" {extra}/>')


def block(name,center,size,color=ASH,**kw):
    return geom(name,"box",center,size,color,**kw)


def cylinder(name,center,r,length,color=STEEL,**kw):
    return geom(name,"cylinder",center,[r,length/2.],color,**kw)


def rod(name,a,b,r,color=STEEL,mass=None,extra=""):
    if mass is not None:
        extra+=f' mass="{mass:.9g}"'
    return (f'<geom name="{name}" type="capsule" fromto="{vec([*a,*b])}" size="{r:.9f}" '
            f'rgba="{color}" {extra}/>')


def inertia(mass,center,dimensions):
    a,b,c=np.square(dimensions)
    moments=mass/12.*np.array([b+c,a+c,a+b])
    return f'<inertial pos="{vec(center)}" mass="{mass:.9g}" diaginertia="{vec(moments)}"/>'


def room(d):
    wall=d["wall"]+d["drive"]
    pieces=[block("back_wall",(wall+.025,0.,1.04),(.025,d["aisle"]*.5,1.04),".76 .78 .74 1")]
    for sign in (-1,1):
        y=sign*d["aisle"]*.5
        # Full-height obstacle at the rear. Keep the foreground clear for a camera.
        pieces.append(block(f"partition{sign}",(wall-.175,y,1.),(.175,.019,1.),".68 .74 .72 1"))
        pieces.append(block(f"edge{sign}",((wall-.35)/2.-.6,y,.105),
                            ((wall-.35)/2.+.6,.019,.105),EDGE))
    if d.get("observed_sides"):
        for j,w in enumerate(d["observed_sides"]):
            a,b,h=w["start"],w["end"],w["height"]*.5
            y=w["sign"]*(w["clear"]+.028)
            pieces.append(block(f"observed_side{j}",((a+b)*.5,y,h),((b-a)*.5,.028,h),FOREST))
    elif d.get("skirt"):
        near=d["drive"]+d["front"]-.156
        far=wall-.35
        pieces.append(block("side_return",((near+far)*.5,d["skirt"]*.5*d["aisle"],.545),
                            ((far-near)*.5,.021,.545),FOREST))
    if d.get("other_return"):
        h=.5*d["other_return"]
        pieces.append(block("opposite_return",((near+far)*.5,-d["skirt"]*.5*d["aisle"],h),
                            ((far-near)*.5,.021,h),FOREST))
    if d.get("overhang"):
        depth=d["overhang"]*.5
        width=min(.65,d["aisle"]*.5-.030)
        pieces.append(block("upper_unit",(wall-depth,0.,d["z"]+d["under"]+.198),
                            (depth,width,.198),CREAM))
        if d.get("steps"):  # control/see.py: a guessed cabinet of several depths, each as low as nothing was seen to pass under it
            top=d["z"]+d["under"]+.396
            pieces[-1:]=[block("upper_unit"+str(n or ""),((a+b)*.5,0.,(z+top)*.5),((b-a)*.5,width,(top-z)*.5),CREAM)
                         for n,(a,b,z) in enumerate(d["steps"])]
    return "".join(pieces)


def furnishing(d):
    k=d["item"]
    x,y,z=d["x"]+d["drive"],d["y"],d["z"]
    near,wall=d["drive"]+d["front"],d["drive"]+d["wall"]
    mid=(near+wall)*.5
    depth=(wall-near)*.5
    half=min(.66,.5*d["aisle"]-.03)
    if k=="sock":
        return block("bench",(wall-.048,0.,.362),(.048,half,.362),FOREST)
    if k in FURNITURE:
        # The moving front and handle are added separately.
        face=x+.064
        h=.115 if k=="drawer" else .293
        parts=[block("sill",((face+wall)*.5,y-.095,(z-h)*.5),((wall-face)*.5,.384,(z-h)*.5),FOREST),
               block("lintel",((face+wall)*.5,y-.095,z+h+.023),((wall-face)*.5,.40,.023),ASH)]
        for sign in (-1,1):
            parts.append(block(f"side{sign}",((face+wall)*.5,y-.095+.375*sign,z),
                               ((wall-face)*.5,.009,h),CREAM))
        parts.append(block("inside_back",(wall-.015,y-.095,z),(.015,.36,h),DARK))
        return "".join(parts)
    parts=[block("surface",(mid,0.,z-.020),(depth,half,.020),ASH)]
    # A recessed kitchen plinth leaves only ordinary toe clearance.
    parts.extend([block("case",(mid+.014,0.,(z-.135)*.5+.095),(depth-.020,half-.008,(z-.135)*.5),FOREST),
                  block("plinth",(mid+.052,0.,.0475),(depth-.055,half-.050,.0475),DARK)])
    for j in (-1,1):
        parts.append(block("panel"+str(j),(near+.022,j*.50*half,(z-.145)*.5+.099),
                           (.012,.496*half,(z-.145)*.5),".31 .50 .47 1"))
        parts.append(rod(f"knob{j}",(near-.007,j*.50*half-.065,z-.123),
                         (near-.007,j*.50*half+.065,z-.123),.009,STEEL))
    if k=="shelf":
        parts.append(block("upper_shelf",(.5*(wall+near+.05),y,z+d["headroom"]+.016),
                           (depth-.025,.295,.016),ASH))
        for i in (-1,1):
            parts.append(block(f"shelf_side{i}",(.5*(wall+near+.05),y+i*.28,z+.5*d["headroom"]),
                               (depth-.025,.013,.5*d["headroom"]),CREAM))
    if k in ("sink","rack"):
        r=d["lip"]
        width=.173
        parts.append(block("draining_board",(mid,y-.331,z+r*.5),(depth,.154,r*.5),CREAM))
        if k=="sink":
            parts.append(block("basin",(x,y,z+.0005),(.171,width,.0005),STEEL))
            for j in (-1,1):
                parts.append(block(f"lip_x{j}",(x+.163*j,y,z+.5*r),(.008,width,.5*r),STEEL))
                parts.append(block(f"lip_y{j}",(x,y+.165*j,z+.5*r),(.155,.008,.5*r),STEEL))
            parts.append(rod("tap",(x+.187,y+.116,z),(x+.187,y+.116,z+.32),.019,STEEL))
            parts.append(rod("spout",(x+.187,y+.116,z+.32),(x+.018,y+.116,z+.32),.015,STEEL))
        else:
            for j in (-1,1):
                u=x+.155*j
                v=y+.153*j
                parts.append(rod(f"basket_x{j}",(u,y-.153,z+r),(u,y+.153,z+r),.004,DARK))
                parts.append(rod(f"basket_y{j}",(x-.155,v,z+r),(x+.155,v,z+r),.004,DARK))
                for l in range(4):
                    u=x-.117+.078*l
                    parts.append(rod(f"wire{j}_{l}",(u,v,z),(u,v,z+r),.003,DARK))
                    parts.append(rod(f"tine{j}_{l}",(u,y+j*.094,z),(u+.015,y+j*.092,z+r+.018),.004,STEEL))
    if d["clutter"]:
        for j in range(d["clutter"]):
            u,v,level=d["neighbors"][j] if "neighbors" in d else (.086+.074*j,.113,0.)
            parts.append(cylinder(f"neighbor{j}",(x+u,y+v,z+level+.062),.029,.124,
                                  GOLD if not j else BERRY))
    support=f'<geom priority="2" friction="{d["floor_mu"]} .003 .0001" condim="4" '
    return "".join(parts).replace("<geom ",support)


def articulated(d):
    x,y,z=d["x"]+d["drive"],d["y"],d["z"]
    a,b,h,m=d["dims"]
    opened=d["item"]=="drawer"
    if opened:
        joint=(f'<joint name="opening" type="slide" axis="-1 0 0" range="0 .222" '
               f'frictionloss="{d["pull"]}" damping="5"/>')
        parts=[block("front",(.064,0.,0.),(.009,.24,.096),MINT),
               block("tray",(.186,0.,-.083),(.111,.232,.008),CREAM),
               rod("bar",(0.,-.5*b,0.),(0.,.5*b,0.),.5*a,DARK),
               inertia(m,(.15,0.,0.),(.25,.48,.19))]
        for j in (-1,1):
            parts.append(rod("post"+str(j),(0.,.5*b*j,0.),(.058,.5*b*j,0.),.008,DARK))
    else:
        joint=(f'<joint name="opening" type="hinge" pos=".064 -.312 0" axis="0 0 1" '
               f'range="0 1.22" frictionloss="{d["pull"]}" damping=".31"/>')
        parts=[block("front",(.064,-.132,0.),(.009,.18,.278),MINT),
               rod("bar",(0.,0.,-.5*h),(0.,0.,.5*h),.5*a,DARK),
               inertia(m,(.064,-.132,0.),(.02,.36,.556))]
        for j in (-1,1):
            parts.append(rod("post"+str(j),(0.,0.,.5*h*j),(.058,0.,.5*h*j),.008,DARK))
    return f'<body name="article" pos="{vec([x,y,z])}">'+joint+"".join(parts)+"</body>"


def vessel(d):
    """Faceted hollow vessel. Continuous base and walls with a friction law."""
    k=d["item"]
    a,b,h,m=d["dims"]
    r=a*.5
    lip=.008 if k in ("bowl","plate") else .004
    lower=(.64 if k=="bowl" else .84 if k=="plate" else 1.)*r
    variant=d.get("shape")=="variant"
    if variant:
        lower=(.58 if k=="bowl" else .80 if k=="plate" else .87)*r
    if "base_fraction" in d:
        lower=d["base_fraction"]*r
    rise=h-.004
    tilt=np.arctan2(r-lower,rise)
    length=np.hypot(r-lower,rise)
    parts=[cylinder("foot",(0.,0.,.002),lower,.004,CREAM),
           inertia(m,(0.,0.,h*(.32 if k=="plate" else .44)),(a,b,h))]
    n=d.get("facets",16)
    for i in range(n):
        angle=2*pi*i/n
        radius=(r+lower-lip)*.5
        # Orient the wall along +Z with a radial tilt.
        normal=[cos(angle),sin(angle),0.]
        q=np.array([cos(angle*.5)*cos(tilt*.5),-sin(angle*.5)*sin(tilt*.5),
                    cos(angle*.5)*sin(tilt*.5),sin(angle*.5)*cos(tilt*.5)])
        parts.append(block("wall"+str(i),(radius*normal[0],radius*normal[1],.004+.5*rise),
                           (.5*lip,r*tan(pi/n),.5*length),CREAM if i else BERRY,
                           extra=f'quat="{vec(q)}"'))
    if k=="mug":
        # An ordinary D handle on the +X side, separate from the rim.
        chain=[(r,0.,h*.18),(r+.035,0.,h*.24),(r+.043,0.,h*.62),(r+.035,0.,h*.79),(r,0.,h*.80)]
        if variant:
            chain=[(-x,y,z) for x,y,z in chain]
        for i,(p,q) in enumerate(zip(chain,chain[1:])):
            parts.append(rod("handle"+str(i),p,q,.006,BERRY))
    return parts


def brush(d):
    """Retail envelope with a dry handle and seven independently sliding bristle bundles."""
    a,_,h,m=d["dims"]
    parts=[cylinder("stock",(0.,0.,.346*h),.48*a,.12*h,MINT,mass=.17*m),
           cylinder("neck",(0.,0.,.50*h),.36*a,.19*h,CREAM,mass=.14*m),
           cylinder("grip",(0.,0.,.777*h),.50*a,.365*h,DARK,mass=.46*m),
           cylinder("button",(0.,0.,.98*h),.30*a,.04*h,BERRY,mass=.09*m)]
    for i in range(7):
        angle=pi*i/3
        r=.344*a if i else 0.
        xy=r*np.array([cos(angle),sin(angle)])
        stiffness=d.get("brush_k",2450.)/7.
        joint=(f'<joint name="flex{i}" type="slide" axis="0 0 1" range="-.001 .012" '
               f'stiffness="{stiffness}" damping="1.35"/>')
        tile=cylinder("bristle"+str(i),(0.,0.,.143*h),.149*a,.286*h,CREAM,mass=.02*m)
        parts.append(f'<body name="tuft{i}" pos="{vec([*xy,0.])}">'+joint+tile+'</body>')
    return parts


def article(d):
    k=d["item"]
    if k in FURNITURE:
        return articulated(d).replace("<geom ",f'<geom priority="1" friction="{d["mu"]} .003 .0001" condim="4" ')
    x,y,z=d["x"]+d["drive"],d["y"],d["z"]
    a,b,h,m=d["dims"]
    start=.0011 if k=="sink" else .0001
    origin=f'<body name="article" pos="{vec([x,y,z+start])}" euler="0 0 {d["yaw"]}"><freejoint name="object"/>'
    if k in (*motion.DISHES,"rack","sink"):
        parts=vessel(d)
    elif k=="palmbrush":
        parts=brush(d)
    elif k=="bin":
        parts=[inertia(m,(0.,0.,h*.44),(a,b,h)),block("bottom",(0.,0.,.004),(.5*a,.5*b,.004),MINT)]
        for i in (-1,1):
            parts.append(block(f"long{i}",(0.,i*(.5*b-.0055),.5*h),(.5*a,.0055,.5*h),MINT))
            parts.append(block(f"short{i}",(i*(.5*a-.0055),0.,.5*h),(.0055,.5*b-.011,.5*h),MINT))
    elif k=="spoon":
        parts=[inertia(m,(.026,0.,.5*h),(a,b,h)),
               block("stem",(0.,0.,h*.5),(.40*a,b*.30,h*.50),STEEL),
               geom("scoop","ellipsoid",(a*.375,0.,.8*h),(.15*a,.78*b,.8*h),STEEL)]
    elif k=="scrubber" and d.get("sponge_k"):
        from .work_pad import parts as tiles
        parts=tiles(d)
    elif k=="scrubber":
        parts=[block("sponge",(0.,0.,h*.58),(.5*a,.5*b,.42*h),GOLD,mass=m*.8),
               block("scour",(0.,0.,h*.08),(.5*a,.5*b,.08*h),FOREST,mass=m*.2)]
    elif k=="shelf":
        parts=[cylinder("jar",(0.,0.,.46*h),.50*a,.92*h,CREAM,mass=m*.88),
               cylinder("cap",(0.,0.,.96*h),.51*a,.08*h,BERRY,mass=m*.12)]
    elif k=="handoff":
        parts=[block("box_body",(0.,0.,.5*h),(.5*a,.5*b,.5*h),GOLD,mass=m)]
    elif k=="block":
        parts=[block("toy",(0.,0.,.5*h),(.5*a,.5*b,.5*h),BERRY,mass=m)]
    else:
        raise ValueError(k)
    # Object friction takes precedence over pads. The support has priority two.
    law=f'<geom priority="1" friction="{d["mu"]} .003 .0001" condim="4" '
    return origin+"".join(parts).replace("<geom ",law)+"</body>"


def mobile(c,plan):
    d=c["room"]
    b=Build(DESIGNS[c["design"]],c["dt"])
    b.configure_pad(c)
    b.base([(side,p) for side,p in zip((1,-1),plan.path.values[0,1:].reshape(2,6),strict=True)],
           .092 if c.get("neutral") else plan.gap,tire=d["tire"])
    if c.get("camera_mount"):
        from .home_view import mount
        if c["design"]!="outboard155":
            raise ValueError("Onboard mounts use the outboard posts")
        body=b.bodies[-1]
        assert body.endswith("</body>")
        b.bodies[-1]=body[:-7]+mount(c["camera_mount"])+"</body>"
    for tag in "ab":
        b.equalities.append(f'<joint joint1="{tag}l" joint2="{tag}r" polycoef="0 1 0 0 0" '
                            'solref=".003 1" solimp=".94 .99 .001"/>')
    b.flags='<flag multiccd="enable"/>'
    return b


def build(c,plan=None):
    if plan is None:
        plan=motion.make(c)
    d=c["room"]
    b=mobile(c,plan)
    if c.get("sponge_k"):
        d=dict(d,sponge_k=c["sponge_k"])
    b.bodies.extend((room(d),furnishing(d),article(d)))
    m,v,xml=b.create()
    return b,m,v,xml,plan
