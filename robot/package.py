"""R1.3 actuator space, support envelopes and joint order in local SI frames."""
import contextlib
from dataclasses import dataclass,replace
from itertools import combinations

import numpy as np

REACH=.151
STEP=.120
HIGH=.180
REMOTE=.240
YAW_AXLE=-np.sqrt(.040**2-.036**2)
BACK=.040
DECK=.088
FRONT=.106
STEM=.118
YAW_Z=.092
BLOCKS=("yawcase","yoke","pitchl","pitchr","gearl","gearr","pinionl","pinionr")


@dataclass(frozen=True)
class Box:
    name:str
    lo:tuple
    hi:tuple

    @property
    def mid(self):
        return (np.array(self.lo)+self.hi)*.5

    @property
    def size(self):
        return np.subtract(self.hi,self.lo)

    def gap(self,other):
        d=np.maximum(np.subtract(self.lo,other.hi),np.subtract(other.lo,self.hi))
        return min(0.,np.max(d))+np.linalg.norm(np.maximum(d,0.))

    def contains(self,other):
        return min(*np.subtract(other.lo,self.lo),*np.subtract(self.hi,other.hi))


def bilateral(key,x,y,z):
    for sign,key2 in ((1,"l"),(-1,"r")):
        a,b=sorted((sign*y[0],sign*y[1]))
        yield Box(key+key2,(x[0],a,z[0]),(x[1],b,z[1]))


def servos(travel=0.,high=False,remote=False):
    """Bounding boxes at neutral orientation. Long side points away from the shaft."""
    if abs(travel)>.0035:
        raise ValueError("Outside the protected travel")
    if remote:
        x=YAW_AXLE-REMOTE
        yield from bilateral("yaw",(x-.0352,x+.0102),(.0236,.0484),(.099,.137))
    elif high:
        yield from bilateral("yaw",(YAW_AXLE-.0352,YAW_AXLE+.0102),(.0236,.0484),(.158,.196))
    else:
        yield from bilateral("yaw",(-.0992,-.0538),(.0196,.0444),(.104,.142))
    yield from bilateral("pitch",(-.0124,.0124),(.027,.065),(.0218,.0672))
    yield from bilateral("roll",(.049,.087),(.0288,.0742),(-.0124,.0124))
    yield Box("jaw",(.049,-.0242+travel,-.0124),(.087,.0212+travel,.0124))


def cases(high=False,remote=False):
    if remote:
        yield Box("yawcase",(-.302,-.050,.080),(-.208,.050,.158))
        yield Box("beltcase",(-.263,-.023,.138),(.023,.023,.154))
    elif high:
        yield Box("yawcase",(-.057,-.050,.145),(.024,.050,.207))
    else:
        yield Box("yawcase",(-.108,-.048,.082),(.020,.048,.148))
    yield Box("yoke",(-.016,-.068,.069),(.016,.068,.077))
    yield from bilateral("pitch",(-.014,.014),(.026,.066),(.020,.069))
    yield Box("palm",(BACK,-.080,-.025),(DECK,.080,.023))
    yield Box("guide",(DECK,-.075,-.026),(FRONT,.075,.026))


def fit(high=False,remote=False):
    source={b.name:b for b in cases(high,remote)}
    measured={}
    for u in (-.0035,0.,.0035):
        boxes=list(servos(u,high,remote))
        for a,b in combinations(boxes,2):
            # Only boxes rigidly in a common subassembly have invariant clearance.
            group=lambda k: "palm" if k.startswith("roll") or k=="jaw" else k[:-1]
            if group(a.name)==group(b.name):
                key=a.name+"-"+b.name
                measured[key]=min(measured.get(key,1.),a.gap(b))
        for b in boxes:
            k="palm" if b.name.startswith("roll") or b.name=="jaw" else "yawcase" if b.name.startswith("yaw") else b.name
            measured[b.name]=min(measured.get(b.name,1.),source[k].contains(b))
    return {k:round(d*1000.,6) for k,d in measured.items()}


def added_mass(extension):
    """Scale the existing 24 mm stem with length. No change to cross-section."""
    return .044*extension/.024


def slide_mass(design):
    """One pad and stem, including the physical length needed at this reach."""
    return .065+.044+added_mass(design.stem_extra)


def pitch_moment(extension=0.):
    """kg m about pitch at horizontal extension, excluding the yaw carriage."""
    return (.060*BACK*.5+.365*(BACK+DECK)*.5+.120*(DECK+FRONT)*.5+
            (.088+2.*added_mass(extension))*(STEM+.5*extension)+.130*(REACH+extension))


def box(tag,volume,mass,color,offset=0.,alias=None):
    from .machine import vec
    center=volume.mid+[offset,0.,0.]
    return (f'<geom name="{tag}{alias or volume.name}" type="box" pos="{vec(center)}" '
            f'size="{vec(.5*volume.size)}" mass="{mass}" rgba="{color}"/>')


def structure(tag,length,joints,guide,paint,metal,height=STEP,remote=False,carrier=.120,gears=None):
    """Seven motor envelopes. Fork pitches around the local Y axis and roll is downstream."""
    from .machine import vec
    volumes={b.name:b for b in cases(height==HIGH,remote)}
    z=f"{height:.6g}"
    fore=(f'<geom type="capsule" name="{tag}fore" fromto="0 0 {z} {length} 0 {z}" size=".023" mass=".37" rgba="{metal}"/>'
          f'<geom type="capsule" name="{tag}riser" fromto="0 0 0 0 0 {z}" size=".022" mass=".07" rgba="{metal}"/>'
          f'<geom type="capsule" name="{tag}drop" fromto="{length} 0 {YAW_Z} {length} 0 {z}" size=".018" mass=".07" rgba="{metal}"/>')
    fore+=box(tag,volumes["yawcase"],.160 if remote else .19,paint,length)
    if remote:
        fore+=box(tag,volumes["beltcase"],.030,metal,length)
    head=(f'<body name="{tag}turret" pos="{length} 0 0">{joints[3]}'
          f'<site name="{tag}cut" size=".003"/>')
    head+=box(tag,volumes["yoke"],.031,metal)
    wheel,pinion=.021,.013
    if gears:
        from .wrist_load import TEETH
        wheel,pinion=(.0005*(n+2) for n in TEETH[gears][1])
    for suffix,sign in (("l",1),("r",-1)):
        head+=box(tag,volumes["pitch"+suffix],.078,paint)
        for name,z,r,m in [("gear",0.,wheel,.016),("pinion",.032,pinion,.008)]:
            pts=vec([0.,.018*sign,z,0.,.025*sign,z])
            head+=(f'<geom type="cylinder" name="{tag}{name}{suffix}" fromto="{pts}" '
                   f'size="{r}" mass="{m}" rgba="{metal}"/>')
    head+=(f'<body name="{tag}pitching">{joints[4]}'
           f'<geom type="cylinder" name="{tag}spindle" fromto="0 0 0 .040 0 0" size=".015" mass=".046" rgba="{metal}"/>'
           f'<geom type="cylinder" name="{tag}trunnion" fromto="0 -.018 0 0 .018 0" size=".009" mass=".014" rgba="{metal}"/>'
           f'<body name="{tag}wrist">{joints[5]}')
    core=box(tag,volumes["palm"],.365,paint)
    if not guide:
        core+=box(tag,volumes["guide"],carrier,metal,alias="carrier")
    return fore,head,core


def slide(tag,metal,carrier=.120):
    return box(tag,next(b for b in cases() if b.name=="guide"),carrier,metal)


def set_length(node,tag,end,height=STEP,remote=False):
    from .machine import vec
    node.find(f"geom[@name='{tag}drop']").set("fromto",vec([end,0,YAW_Z,end,0,height]))
    loc=cases(height==HIGH,remote)
    point=next(loc).mid+[end,0.,0.]
    if remote:
        node.find(f"geom[@name='{tag}beltcase']").set("pos",vec(next(loc).mid+[end,0.,0.]))
    node.find(f"geom[@name='{tag}yawcase']").set("pos",vec(point))


def linked_mass(name):
    return dict(fore=["riser","drop","yawcase"],
                palm=["spindle","trunnion",*BLOCKS[1:]]).get(name,[])


@dataclass(frozen=True)
class Unit:
    """What a wrist that somebody could build weighs beyond the spindle, the trunnion and the two pitch wheels of
    structure(), 92 g together. An option, off by default: c["wrist_unit"] names one of UNITS. Calculated, nothing built.

    pitching  kg, x and z (m, from the pitch axis) of what is added to the part that pitches and doesn't roll
    palm      kg, x and z of what is added to the part that turns with the palm
    yoke      kg, x and z of what is added between the yaw and the pitch joint
    half      half sizes of the box over which the added pitching mass is spread, for its inertia
    case      lower and upper corner of the box that can hit something, or ()
    tail      the same of a second one, for what hangs behind and below
    more      further boxes that can hit something: (body: pitching, turret or fore, name, lower corner, upper corner), m, from the point where yaw and pitch axis cross
    """
    pitching:tuple=(0.,0.,0.)
    palm:tuple=(0.,0.,0.)
    yoke:tuple=(0.,0.,0.)
    half:tuple=(.036,.018,.032)
    case:tuple=()
    tail:tuple=()
    more:tuple=()

    @property
    def kg(self):
        return self.pitching[0]+self.palm[0]+self.yoke[0]

    @property
    def lever(self):
        """kg m about the pitch axis, by design, with the hand level."""
        return sum(m*x for m,x,_ in (self.pitching,self.palm))

    @property
    def lever_down(self):
        """The same with the hand pointing straight down."""
        return sum(m*z for m,_,z in (self.pitching,self.palm))


# drawn: hardware/hand/manifest.json, wrist, as it stands: a 50 kg bar that hangs behind two leaves. The part that pitches has 331.8 g, 1.10 mm in front of the pitch axis and 3.84 mm below it. Less the
# 92 g of structure(), of which only the 46 g of the spindle sit off the axis (20 mm), 239.8 g remain, 2.3 mm behind and 5.3 mm below. With the palm turn 71.3 g: axle, roll pinions,
# discs and screws. The printed hand counts 19 g of them already (params.PALM_G: two pinions, and the end of the axle). The yoke with pitch servos, cheeks, pinions and the clutch has 571.1 g with its middle
# 60 mm above the pitch axis, structure() 203 g there. The forearm end with cage, yaw servos, pulleys, belt and the tube of 365 mm comes to .86 kg, structure() has .70: the .16 kg too much are the cage, the servo plate and what holds it, and they are
# added to the yoke, .16 m further out than they are. case: hub, foot, spool, pitch
# wheels and roll wheel up to the back of the palm, tail: bracket, bar and converter with its plug and its wires.
# more: what stands out of the shapes of structure(). The arms of the yoke reach 18 mm below the pitch axis, the ends of the M6 stand 12 mm out of them on both sides. cheek: the wide part of each arm, two sheets on its outside and
# the heads of their M3. motor: a pitch servo, 73 mm from the middle. On the forearm the cage, the heads of its four M5 below it, the two long screws of the servo plate up to the cage, the front of that plate with its strip and their back end (heel), the
# belt, which is as wide as the two servo pulleys at the back, in three steps, the last with the clutch, the bridge over the servo pulleys, and the cables that bend out of the spindle.
# What still stands out, by the solids themselves at 650 poses of yaw, pitch and roll. Rigid: the upper cross bar of the yoke at its corners 7.4 mm, its washers, screws and nuts 3.1 to 3.9; they lie between the two arms, under the cage. Everything else rigid
# 2.0 or less, the head of the M5 at the lower end of the bar 1.6. Soft: the cable below the hub 7.1 mm, the cable lead into the palm 6.0, the coil in front of the pitch wheels 3.2. They give way.
# The drawing before had a printed block 46 mm longer at the back with a heel behind it, narrower pulleys, the pitch servos 6.7 mm further in, the plug of the converter 9.4 mm behind the tail and that screw head 5 mm in front of it; no batch of it but pkg5-dr2
# would have known plug and head, and that one was cancelled. The planners take a name that begins with l or r behind the letter of the arm for a finger, so no box here begins so.
# blocks: the concept of 26 December, the "drawn" of every batch up to 55cb79d. The part that pitches has 432.7 g, 5.82 mm in front of the pitch axis and
# .23 mm above it. Less the 92 g of structure(), of which only the 46 g of the spindle sit off the axis (20 mm), 340.7 g remain at 4.69 mm. The axle
# with its collar, 48 g, turns with the palm; their middle, 33 mm, is read from the drawing. The case is box_mm of the manifest up to the back of the palm, 40 mm.
# light: a wrist that pitches with 200 g and is nobody's design: the same middle, axle and case.
OUTSIDE=tuple((body,name+side,(x0,min(s*y0,s*y1),z0),(x1,max(s*y0,s*y1),z1)) for body,name,x0,x1,y0,y1,z0,z1 in (
    ("turret","arm",-.018,.018,.0253,.0317,-.018,.0660),("turret","shoulder",-.0215,.0215,.0253,.0367,.0650,.0974),("turret","end",-.006,.006,.0317,.0437,-.006,.006),
    ("turret","cheek",-.0215,.0215,.0253,.0401,.0105,.0665),("turret","motor",-.0124,.0124,.0352,.0731,.0218,.0672),
    ("fore","cage",-.082,.027,0.,.027,.1001,.1399),("fore","bolts",-.0783,-.0377,.0169,.0255,.0951,.1001),("fore","jacks",-.1839,-.082,0.,.0142,.1350,.1444),("fore","plate",-.208,-.1839,0.,.0175,.1350,.1444),("fore","heel",-.3045,-.3015,0.,.0161,.1350,.1414),
    ("fore","back",-.208,-.140,0.,.0470,.1440,.1540),("fore","mid",-.140,-.070,0.,.0405,.1440,.1540),("fore","near",-.070,.0280,0.,.0340,.1412,.1580),("fore","bridge",-.2560,-.2148,0.,.0360,.1541,.1590),
    ("fore","cable",-.100,.0055,0.,.0055,.1580,.1654)) for side,s in (("l",1.),("r",-1.)))
UNITS={"drawn":Unit((.2398,-.0023,-.0053),(.052,.037,0.),(.527,0.,.060),case=((-.023,-.026,-.026),(.040,.026,.026)),tail=((-.0447,-.0212,-.0455),(-.0099,.0212,.0095)),more=OUTSIDE),
       "blocks":Unit((.3407,.00469,.00029),(.048,.033,0.),case=((-.032,-.0181,-.0285),(.040,.0181,.0356)))}
UNITS["light"]=replace(UNITS["blocks"],pitching=(.108,.00226,.00029))
# To tell weight from size. bare: the weight as drawn without a case. trim: the case ends 28 mm above the axis, where the metal does; the 7.6 mm above it are the board of the
# converter at the back. flush: nothing stands out over the 26 mm of the jaw carrier, above or below.
UNITS["bare"]=replace(UNITS["blocks"],case=())
UNITS["trim"]=replace(UNITS["blocks"],case=((-.032,-.0181,-.0285),(.040,.0181,.028)))
UNITS["flush"]=replace(UNITS["blocks"],case=((-.032,-.0181,-.026),(.040,.0181,.026)))
UNITS["hull"]=Unit(case=UNITS["drawn"].case,tail=UNITS["drawn"].tail,more=UNITS["drawn"].more)      # as large as drawn and without any weight beyond the 92 g
# Which part of the drawing costs a request: the weight as drawn, less the bar that hangs behind and below, or less the belt with its cables. Nobody's design.
UNITS["tailless"]=replace(UNITS["drawn"],tail=())
UNITS["beltless"]=replace(UNITS["drawn"],more=tuple(b for b in UNITS["drawn"].more if b[1][:-1] not in ("back","mid","near","cable")))


def fit_unit(xml,unit,sample=None):
    """Put the unit into a finished model. Its true mass misses the design by up to 2 %, as the other parts of the arm, but by a stream of its own."""
    import xml.etree.ElementTree as ET
    from . import cad_load
    from .machine import vec,METAL
    root=ET.fromstring(xml)
    draw=np.random.default_rng([sample,319]) if sample is not None else None
    for tag in "ab":
        share=draw.uniform(.98,1.02) if draw is not None else 1.
        body=root.find(f".//body[@name='{tag}pitching']")
        m,x,z=unit.pitching
        if m:
            body.append(ET.Element("geom",name=tag+"unit",type="box",pos=vec([x,0.,z]),size=vec(unit.half),mass=f"{share*m:.10g}",
                                   contype="0",conaffinity="0",rgba=METAL))
        for key,corners in (("case",unit.case),("tail",unit.tail)):
            if corners:
                lo,hi=map(np.array,corners)
                body.append(ET.Element("geom",name=tag+key,type="box",pos=vec(.5*(lo+hi)),size=vec(.5*(hi-lo)),mass="0",rgba=METAL))
        turret=root.find(f".//body[@name='{tag}turret']")
        for where,key,lo,hi in unit.more:
            on,lo,hi=root.find(f".//body[@name='{tag}{where}']"),np.array(lo),np.array(hi)
            shift=np.array([float(turret.get("pos").split()[0]),0.,0.]) if where=="fore" else 0.
            on.insert(1,ET.Element("geom",name=tag+key,type="box",pos=vec(.5*(lo+hi)+shift),size=vec(.5*(hi-lo)),mass="0",rgba=METAL))
        m,x,z=unit.yoke
        if m:
            root.find(f".//body[@name='{tag}turret']").insert(1,ET.Element("geom",name=tag+"extra",type="box",pos=vec([x,0.,z]),size=".015 .040 .035",mass=f"{share*m:.10g}",
                                                                          contype="0",conaffinity="0",rgba=METAL))
        m,x,z=unit.palm
        if m:       # a body of its own, fixed to the wrist. Added to the inertia of the hand itself it was lost with the printed hands, which replace that later (hardware/hand/mjcf.py, edit)
            axle=ET.SubElement(body.find(f"body[@name='{tag}wrist']"),"body",name=tag+"axle")
            cad_load.inertia(axle,cad_load.box(1e3*share*m,[1e3*x,0.,1e3*z],[17.,8.,8.]))
    return ET.tostring(root,encoding="unicode")


@contextlib.contextmanager
def carried():
    """The arm's own model knows the design mass of the unit: the balance of lift and pitch, robot.instruments.gravity. As with the bodies
    of package 6 the compiled stepper then asks this function at every tick. A design without a unit gets what it always got."""
    from . import instruments
    plain=instruments.gravity
    def gravity(d,enc):
        ff=plain(d,enc)
        if d.unit is not None:
            ff[::6]+=9.81*d.unit.kg
            ff[4::6]-=9.81*(d.unit.lever*np.cos(enc[4::6])+d.unit.lever_down*np.sin(enc[4::6]))
        return ff
    gravity.unit=True
    instruments.gravity=gravity
    try:
        yield
    finally:
        instruments.gravity=plain


def case_alone(name):
    """The case of a unit without any weight, for the planner's model: a robot knows by design how large its wrist is. It is named in the settings, c["wrist_case"], because the
    planner of a scored run works in a process of its own, where nothing that is set here arrives. A scored run names it with wrist {"mass": NAME, "plan": true} (score/run.py)."""
    return Unit(case=UNITS[name].case,tail=UNITS[name].tail,more=UNITS[name].more)


class Clearance:
    """Conservative SAT gap for rigid oriented envelopes.

    Use the six face normals of the two enclosing boxes, without cross axes.
    A positive gap is a lower bound on actual separation. A negative one
    requires inspection. It does not measure contact depth.
    """
    def __init__(self,m,pairs):
        import mujoco as mj
        indices=np.array([(i,j) for i,j,_ in pairs])
        self.ids=indices.T
        half=m.geom_size.copy()
        for i in np.unique(indices):
            # Pybind enum equality can depend on operand order with a NumPy scalar.
            kind=int(m.geom_type[i])
            if kind in (int(mj.mjtGeom.mjGEOM_CYLINDER),int(mj.mjtGeom.mjGEOM_CAPSULE)):
                r,h,_=half[i]
                half[i]=r,r,h+(r if kind==int(mj.mjtGeom.mjGEOM_CAPSULE) else 0.)
            elif kind!=int(mj.mjtGeom.mjGEOM_BOX):
                raise ValueError("Missing enclosing box")
        self.ha,self.hb=half[self.ids]
        self.least=np.full(len(pairs),np.inf)
        self.records=[r for _,_,r in pairs]

    def observe(self,v,t):
        a,b=v.geom_xmat.reshape(-1,3,3)[self.ids]
        pa,pb=v.geom_xpos[self.ids]
        delta=(pa-pb)[...,None]
        at,bt=a.transpose(0,2,1),b.transpose(0,2,1)
        r=np.abs(at@b)
        ga=np.abs(at@delta)[...,0]-self.ha-(r@self.hb[...,None])[...,0]
        gb=np.abs(bt@delta)[...,0]-self.hb-(r.transpose(0,2,1)@self.ha[...,None])[...,0]
        d=np.maximum(ga.max(axis=1),gb.max(axis=1))
        if not np.isfinite(d).all():
            raise ValueError("Invalid transform")
        for i in np.flatnonzero(d<self.least):
            self.records[i].update(mm=float(1000*d[i]),t=t)
        np.minimum(d,self.least,out=self.least)
        return float(d.min())


def mast_gap(angle):
    """Horizontal clearance lower bound for the upper-arm capsule to its mast."""
    # Normal to the line through the shoulder. Reject a line that crosses
    # the mast behind the shoulder only if the arm points into that half-plane.
    if np.cos(angle)>=0.:
        return .078-.026
    return .078*abs(np.sin(angle))+.026*np.cos(angle)-.026
