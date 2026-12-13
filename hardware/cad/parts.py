"""Common solid operations and dimensions for the unpowered cartridge, mm."""
from dataclasses import dataclass
from math import pi,cos,sin,sqrt
from functools import lru_cache

import cadquery as cq
import numpy as np
from robot.hub_cell import CATALOG,Cell
from robot.jaw_guide import DATA,STROKE,AXIS,BASE,TOOTH
from robot import tooth
from .rack_check import PLAY,SEGMENTS

# All wrist coordinates are relative to the pitch axis, pointing forward in X.
A=(1,0,0)
B=(0,1,0)
C=(0,0,1)
BEARING=DATA["MGN9H"]
SHELL=25.37
RSTOP=17.
PLUNGER=1.
PIN=1.5
LIMIT=.30
WINDOW=RSTOP*sin(LIMIT)+PIN
PX=91.4
SETUP={"first":"055B05","second":"080B02","wire":"M","method":"matched"}
CELL=Cell(SETUP,np.zeros((1,7)))
CHANNELS=[(sign*r,float(gap),float(length),float(neck)) for sign,r,gap,length,neck in zip(
    (1.,-1.),CELL.r[0],CELL.gap[0],CELL.length,(1.8,2.25),strict=True)]

# Color identifies motion and part type. Envelopes are dimensioning aids.
PALETTE=dict(input="#DE9156",output="#78BBB2",plate="#637B8B",guide="#B0C5C9",
             follower="#D7B558",spring="#D77C58",pin="#5C6771",finger="#297B73",
             silicone="#E7AF4B",step="#E29638",rail="#546777",block="#6574A0",servo="#354F61")


@dataclass
class Part:
    name:str
    body:cq.Shape
    color:str
    kind:str="custom"
    density:float|None=None
    mass_g:float|None=None
    group:str="fixed"

    def weight(self):
        if self.mass_g is not None:
            return self.mass_g
        if self.density is not None:
            return self.body.Volume()*self.density*.001
        return None


def box(lo,hi):
    x,y,z=np.subtract(hi,lo)
    if min(x,y,z)<=0:
        raise ValueError(f"Invalid dimensions {lo}, {hi}")
    return cq.Solid.makeBox(float(x),float(y),float(z),tuple(map(float,lo)))


def cylinder(x,end,r,y=0.,z=0.):
    return cq.Solid.makeCylinder(r,end-x,(x,y,z),A)


def annulus(x,end,outer,inner,y=0.,z=0.):
    return cylinder(x,end,outer,y,z).cut(cylinder(x-.5,end+.5,inner,y,z))


def profile(x,end,points,bore=0.):
    outline=cq.Wire.makePolygon([cq.Vector(x,float(y),float(z)) for y,z in points],close=True)
    holes=[cq.Wire.makeCircle(bore,cq.Vector(x,0,0),cq.Vector(*A))] if bore else []
    return cq.Solid.extrudeLinear(outline,holes,cq.Vector(end-x,0,0))


def spin(body,angle):
    return body.rotate((0.,0.,0.),A,angle*180./pi)


def mirror(body,side):
    return body if side==1 else spin(body,pi)


def shift(body,y):
    return body.translate((0.,float(y),0.))


def disk(body,angle):
    return shift(spin(body,angle),AXIS)


def hole_pattern(shape,x0,x1,points,radius):
    return shape.cut(*[cylinder(x0,x1,radius,y,z) for y,z in points])


@lru_cache(maxsize=1)
def driver():
    # Rounded plate keep-out stays inside the narrower palm up to X=88.
    center=cylinder(87.2,88.2,21.5).fuse(cylinder(88.2,88.7,SHELL)).clean()
    center=hole_pattern(center,87.,89.,[(0.,0.)],3.45)
    center=hole_pattern(center,87.,89.,[(7.,0.),(-7.,0.),(0.,7.),(0.,-7.)],1.60)
    return hole_pattern(center,87.,89.,pins(),PIN)


def pins():
    return [(0.,z) for z,*_ in CHANNELS]+[(RSTOP,0.),(-RSTOP,0.)]


def pocket(z,gap,length,inner):
    # Narrow center lips retain the floating followers when the opposite side loads.
    head=gap+PIN
    end=head+PLUNGER+length
    h=abs(z)
    pts=np.array([(-end,h-2.45),(-head,h-2.45),(-head,h-inner),(head,h-inner),
                  (head,h-2.45),(end,h-2.45),(end,h+2.45),(head,h+2.45),
                  (head,h+1.70),(-head,h+1.70),(-head,h+2.45),(-end,h+2.45)])
    return profile(88.8,94.,pts*np.array([1.,np.sign(z)]))


@lru_cache(maxsize=1)
def drum():
    b=cylinder(88.9,95.55,SHELL)
    cuts=[pocket(*k) for k in CHANNELS]
    for s in (-1.,1.):
        cuts.append(mirror(box((88.8,14.3,-WINDOW),(94.,18.8,WINDOW)),s))
    return b.cut(*cuts,cylinder(88.8,91.6,10.4),cylinder(88.8,95.7,5.1))


@lru_cache(maxsize=1)
def gear():
    return profile(95.55,103.75,tooth.pinion(PLAY,SEGMENTS),6.)


@lru_cache(maxsize=1)
def driven():
    return drum().fuse(gear())


def cassette(q,twist):
    if abs(twist)>LIMIT or not 0.<=q<=STROKE:
        raise ValueError("Outside fit range")
    out=q/tooth.R
    drive=out+twist
    def front(b):
        return disk(b,out)
    def rear(b):
        return disk(b,drive)
    yield Part("drive_plate",rear(driver()),"input",density=2.70)
    yield Part("drum_pinion",front(driven()),"output",density=1.41)
    for k,(y,z) in enumerate(pins()):
        yield Part(f"drive_pin_{k}",rear(cylinder(87.2,93.84,PIN,y,z)),"pin","stock",7.85)
    for k,(y,z) in enumerate(((7.,0.),(-7.,0.),(0.,7.),(0.,-7.))):
        yield Part(f"horn_head_{k}",rear(cylinder(88.7,91.2,2.9,y,z)),"pin","keepout")
    for j,(z,gap,length,_) in enumerate(CHANNELS):
        for sign in (1,-1):
            y=PIN+max(-sign*z*sin(twist),gap)
            free=PIN+gap+PLUNGER+length
            a,b=sorted([y*sign,sign*(y+PLUNGER)])
            shoe=box((88.96,a,z-2.4),(93.84,b,z+2.4))
            name=f"{j}_{'pos' if sign==1 else 'neg'}"
            yield Part("shoe_"+name,front(shoe),"follower",density=1.41)
            p,q1=sorted([sign*(y+PLUNGER),sign*free])
            spring=cq.Solid.makeCylinder(2.3,q1-p,(PX,p,z),B)
            yield Part("spring_"+name,front(spring),"spring","keepout")
    for j,x in enumerate((95.55,99.75)):
        yield Part(f"bearing_{j}",annulus(x,x+4.,6.,3.,AXIS),"block","stock")
    # A shoulder through both inner races is represented as one continuous stud.
    axle=cylinder(91.8,94.8,4.,AXIS).fuse(cylinder(94.8,95.55,3.8,AXIS),
          cylinder(95.55,103.75,3.,AXIS),cylinder(103.75,104.4,3.8,AXIS),
          cylinder(104.4,108.35,1.9,AXIS)).clean()
    yield Part("axle",axle,"pin","keepout",7.85)
    yield Part("inner_shim",annulus(99.55,99.75,3.8,3.,AXIS),"pin","stock",7.85)
    yield Part("outer_shim",annulus(99.55,99.75,5.95,5.35,AXIS),"pin","stock",7.85)


def y_bore(x,y,z,r,length):
    return cq.Solid.makeCylinder(r,length,(x,y,z),B)


def z_bore(x,y,z,r,length):
    return cq.Solid.makeCylinder(r,length,(x,y,z),C)


TRACK=-BEARING.offset
FASTEN=[(y,TRACK+z) for y in (-10.,6.) for z in (-7.5,7.5)]
MOUNTS=[(-15.+20*i,TRACK) for i in range(5)]
GAP=BASE+BEARING.height
CLAMP=GAP+3.
BOLTS=(-8.,11.)


@lru_cache(maxsize=1)
def rail():
    s=box((BASE,-25.,TRACK-4.5),(BASE+6.5,75.,TRACK+4.5))
    s=hole_pattern(s,BASE-.1,BASE+6.6,MOUNTS,1.75)
    return hole_pattern(s,BASE+3.,BASE+6.6,MOUNTS,3.)


@lru_cache(maxsize=1)
def bearing():
    # Reserve the maximum seal length. The nominal carriage is a little shorter.
    dx=BEARING.longest*.5
    b=box((BASE+2.,-2.-dx,TRACK-10.),(GAP,-2.+dx,TRACK+10.))
    b=b.cut(box((BASE-.1,-3.-dx,TRACK-4.6),(BASE+6.6,-1.+dx,TRACK+4.6)))
    return hole_pattern(b,GAP-3.,GAP+.5,FASTEN,1.25)


@lru_cache(maxsize=1)
def spine():
    b=box((104.4,-75.,-17.),(BASE,75.,17.))
    through=MOUNTS+[(-y,-z) for y,z in MOUNTS]
    b=hole_pattern(b,104.,109.,through,1.25)
    b=hole_pattern(b,104.,109.,[(AXIS,0.)],2.)
    through=[(y,z) for y in (-71.,71.) for z in (-4.,4.)]
    b=hole_pattern(b,104.,109.,through,1.65)
    return hole_pattern(b,105.25,109.,through,3.)


@lru_cache(maxsize=2)
def rack(side):
    # Only the tooth pattern is asymmetric about the wrist axis.
    v=tooth.rack(PLAY,side)+[AXIS,0.]
    b=profile(TOOTH-3.75,TOOTH+3.75,v)
    for y in BOLTS:
        b=b.cut(mirror(z_bore(TOOTH,y,-22.,1.05,7.5),side))
    return b


@lru_cache(maxsize=1)
def bracket():
    web=box((GAP,-14.,-24.2),(CLAMP,17.,-.12))
    tab=box((96.1,-12.5,-24.2),(CLAMP,14.5,-21.2))
    stem=box((CLAMP,5.,-19.),(134.,17.,19.))
    b=web.fuse(tab,stem).clean()
    for y in BOLTS:
        b=b.cut(z_bore(TOOTH,y,-25.,1.35,4.),
                cq.Solid.makeCone(2.6,1.35,1.25,(TOOTH,y,-24.2),C))
    # The upper pair of holes is accessed with the pad removed.
    b=hole_pattern(b,GAP-.1,CLAMP+.1,FASTEN,1.6)
    for y,z in FASTEN:
        b=b.cut(cq.Solid.makeCone(1.6,2.8,1.2,(CLAMP-1.2,y,z),A))
        if y>0:
            b=b.cut(cylinder(CLAMP,134.5,3.05,y,z))
    for z in (-11.,11.):
        b=b.cut(y_bore(130.,4.9,z,1.25,9.1))
    return b


@lru_cache(maxsize=2)
def finger(step):
    core=box((126.,2.,-52.),(170. if step else 176.,16.,52.))
    contact=box((126.,0.,-52.),(170. if step else 176.,2.,52.))
    length=44. if step else 104.
    if step:
        core=core.fuse(box((170.,2.,-22.),(176.,16.,22.))).clean()
        contact=contact.fuse(box((170.,0.,-22.),(176.,2.,22.))).clean()
    core=core.cut(box((125.9,4.8,-19.2),(134.2,17.1,19.2)))
    for z in (-11.,11.):
        core=core.cut(y_bore(130.,1.8,z,1.65,3.2),
                      cq.Solid.makeCone(3.1,1.65,1.45,(130.,2.,z),B))
    nose=z_bore(176.,8.,-.5*length,8.,length).intersect(
        box((176.,-1.,-55.),(185.,17.,55.)))
    contact=contact.fuse(nose).clean()
    return core,contact


def jaws(q,step):
    yield Part("spine",spine(),"plate",density=2.70)
    core,contact=finger(step)
    for j,s in enumerate((1,-1)):
        def carried(b):
            return mirror(shift(b,q),s)
        tag=f"{j}_"
        yield Part(tag+"rail",mirror(rail(),s),"rail","stock",mass_g=38.)
        yield Part(tag+"block",carried(bearing()),"block","keepout",mass_g=26.,group=tag)
        yield Part(tag+"rack",shift(rack(s),q*s),"output",density=1.41,group=tag)
        yield Part(tag+"stem",carried(bracket()),"finger",density=1.24,group=tag)
        yield Part(tag+"core",carried(core),"finger",density=.52,group=tag)
        yield Part(tag+"skin",carried(contact),"step" if step else "silicone",density=1.12,group=tag)


@lru_cache(maxsize=1)
def cradle(recess=True):
    # Reserve two printed straps. Rear mount, centering suspension and covers
    # still require a bench design. The servo envelope is never used as a hole jig.
    legs=[]
    for sign in (1.,-1.):
        legs.append(mirror(box((76.,-75.,14.1),(87.6,75.,17.1)),sign))
        legs.append(box((61.,-24.15,min(sign*12.75,sign*15.)),(83.,21.35,max(sign*12.75,sign*15.))))
        legs.append(mirror(box((87.4,67.,-17.1),(91.,75.,17.1)),sign))
        legs.append(mirror(box((90.,67.,-7.),(104.4,75.,7.)),sign))
    b=legs[0].fuse(*legs[1:]).clean()
    if recess:
        # The full rotation of the rear plate fills R21.5 about y=11.1.
        b=b.cut(box((86.8,-34.,-18.),(88.1,34.,18.)))
    return hole_pattern(b,94.4,105.,[(y,z) for y in (-71.,71.) for z in (-4.,4.)],1.25)


def carriage(recess=True):
    yield Part("yoke",cradle(recess),"plate",density=1.24)
    # Conservatively replace the partly invalid STEP by its outer planes.
    yield Part("jaw_servo",box((49.4,-24.012,-12.362),(85.1,21.212,12.362)),
               "servo","keepout",mass_g=55.)
    yield Part("output_horn",cylinder(85.1,87.2,9.60,AXIS),"pin","keepout")


def assembly(q=18.,twist=0.,step=True,travel=0.,recess=True):
    if abs(travel)>3.5:
        raise ValueError("Beyond inspected carrier motion")
    items=[*cassette(q,twist),*jaws(q,step),*carriage(recess)]
    for p in items:
        p.body=shift(p.body,travel)
    for j,sign in enumerate((1,-1)):
        outer=mirror(box((49.,28.8,-12.4),(87.,74.2,12.4)),sign)
        items.append(Part(f"roll_servo_{j}",outer,"servo","keepout",mass_g=55.,group="wrist"))
    assert len(items)==len(set(p.name for p in items))
    return items
