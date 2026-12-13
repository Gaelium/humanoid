"""G3b. Free fabric and the complete mobile robot on uninterrupted surfaces."""
from dataclasses import dataclass
from math import cos,sin,ceil
import numpy as np

from . import home_room,home_domain as domain,home_motion as motion,wheel_space
from .home_transfer import faults
from .machine import vec,DESIGNS
from .textile import rectangle,Sheet
from .ledger import digest,canonical


@dataclass
class Piece:
    kind:str
    size:tuple
    mass:float
    height:float
    thickness:float
    center:tuple
    yaw:float
    mu:float

    def footprint(self,pitch):
        L,W=self.size
        s=rectangle([max(4,1+ceil(u/pitch)) for u in self.size],self.size)
        x,y,_=s.vertices.T
        if self.kind=="sock":
            # Flat, collapsed outline. Tapered toe and offset heel.
            u=x/L
            rel=np.interp(u,[0.,.14,.47,.63,.74,1.],[.76,.76,.67,1.,.87,.53])
            bias=np.interp(u,[0.,.4,.63,1.],[0.,0.,.115,-.035])
            y[:]=W*bias+(y-W*.5)*rel
        else:
            y-=W*.5
        x-=L*.5
        return Sheet(s.vertices,s.triangles)

    def xml(self,name,pitch,d):
        s=self.footprint(pitch)
        c,sn=cos(self.yaw),sin(self.yaw)
        world=s.vertices@np.array([[c,sn,0.],[-sn,c,0.],[0.,0.,1.]])
        height=d["z"]+self.height+self.thickness*.5+.00035
        center=(self.center[0]+d["drive"],self.center[1],height)
        color={"towel":".11 .62 .59 1","sock":".78 .31 .18 1","cloth":".30 .40 .67 1"}[self.kind]
        # Bending only. The edge equalities approximate inextensibility.
        # At h=.5 mm and nu=.25, the plate stiffness for 3.6 MPa is 4e-5 Nm.
        return f"""
        <flexcomp name="{name}" type="direct" dim="2" point="{vec(world.ravel())}"
             element="{' '.join(map(str,s.triangles.ravel()))}" pos="{vec(center)}"
             mass="{self.mass}" radius="{self.thickness*.5}" rgba="{color}">
          <contact selfcollide="auto" internal="true" friction="{self.mu} .002 .0001"
                   condim="3" solref=".003 1" solimp=".95 .995 .001"/>
          <edge equality="true" solref=".002 1" solimp=".95 .995 .001"/>
          <elasticity young="3600000" poisson=".25" damping=".0001"
                      thickness=".0005" elastic2d="bend"/>
        </flexcomp>"""


def pieces(d):
    k=d["item"]
    L,W,T,m=d["dims"]
    center=d["x"],d["y"]
    if k in ("towel","sock"):
        return [Piece(k,(L,W),m,0.,T,center,d["yaw"],d["mu"])]
    if k!="pile":
        raise ValueError(k)
    # One larger towel, a smaller skewed cloth and one offset collapsed sock.
    # They settle together during approach. The cuff is never pinned or lifted.
    a,b=center
    return [Piece("towel",(L,W),.45*m,0.,.003,center,d["yaw"],d["mu"]),
            Piece("cloth",(.78*L,.71*W),.25*m,.0033,.002,(a+.016,b+.031),d["yaw"]-.23,.41),
            Piece("sock",(.74*L,.245*W),.30*m,.0056,.004,(a+.008,b-.014),d["yaw"]+.13,.54)]


def touch(d,arms,compression):
    top=pieces(d)[-1]
    L,W=top.size
    height=d["z"]+top.height+top.thickness+.029-compression
    result={}
    for tag in arms:
        sign=1 if tag=="a" else -1
        x,y=motion.rotate(top.yaw,[-L*.5+.001,sign*.28*W if len(arms)==2 else 0.])
        result[tag]=np.array([top.center[0]+x,top.center[1]+y,height,top.yaw,motion.DOWN,
                              sign*motion.DOWN])
    return result


def request(z):
    d=z["room"]
    arms=z["grasp"]
    goal=touch(d,arms,z["compression"])
    p=motion.Program(z)
    p.gap=.036
    p.effort=2.3
    p.start(motion.stowed())
    p.add("Stand by",.40)
    p.add("Approach",1.98,base=d["drive"])
    p.add("Park",.60)
    def offset(h):
        return {k:motion.moved(pt,z=h) for k,pt in goal.items()}
    if d["item"]=="sock":
        p.add("Extend",2.91,{k:motion.moved(pt,z=1.056-pt[2]) for k,pt in goal.items()})
        p.add("Lower",10.75,offset(.123))
    else:
        p.add("Set height",2.,{k:motion.moved(p.poses["ab".index(k)],z=pt[2]+.094-1.056)
                               for k,pt in goal.items()})
        p.add("Extend",2.91,offset(.094))
    p.add("Align",1.65,offset(.020))
    p.add("Descend",.48,goal)
    p.add("Touch",.18)
    p.add("Grip",1.60,grip=arms)
    p.add("Lift",1.18,offset(.068),arms)
    p.add("Hold",.35,grip=arms)
    if z.get("half_fold"):
        from .towel_turn import extend
        extend(p,z,goal)
        return p.finish()
    p.add("Lower cloth",1.18,offset(.006),arms)
    p.add("Release",1.60)
    p.add("Withdraw",1.25,offset(.092))
    p.add("Settle",.56)
    return p.finish()


def prepare(c):
    d=domain.layout.nominal(c["task"]) if c["cell"]=="nominal" else domain.conditions(c)
    z=domain.program(c,d)
    if c["mode"] not in ("M","E") or d["item"] not in domain.layout.SOFT:
        raise ValueError("Use M or E for an ordinary textile scene")
    z.update(design=c["design"],neutral=True,low_return=True,dt=c.get("dt",.00025),
             compression=c["compression"],pitch=c["pitch"],short_end=c.get("short_end",""))
    if c.get("half_fold"):
        if c["model"]!="hybrid_pick" or c["cell"]!="nominal" or c["task"]!="towel":
            raise ValueError("Use a coupled towel trial")
        z.update(half_fold=True,camera_mount="right")
    if not 0.<=z["compression"]<=.002:
        raise ValueError("Excessive downward displacement")
    if d["item"]=="sock":
        g=touch(d,"a",z["compression"])["a"]
        options=wheel_space.select(c["design"],g,domain.offsets(d))
    else:
        arms="ab" if d["item"]=="towel" else "a"
        options=[(None,step,arms,None) for step in domain.offsets(d)]
    stops=[]
    for _,step,arms,gap in options:
        z.update(room=domain.shift(d,step),grasp=arms)
        p=request(z)
        problems=faults(p)
        stops.append(dict(mm=1000.*step,arm=arms,flags=problems,
                          wheel_mm=None if gap is None else gap*1000.))
        if not problems:
            break
    return z,p,dict(stops=stops,room_sha256=digest(canonical(d).encode()),
                    program=p.check,executed=not problems,time_s=p.duration)


def build(c,z,p):
    d=z["room"]
    b=home_room.mobile(z,p)
    b.bodies.extend((home_room.room(d),home_room.furnishing(d)))
    articles=pieces(d)
    for i,piece in enumerate(articles):
        b.bodies.append(piece.xml("layer"+str(i),c["pitch"],d))
    # Body support friction is prescribed for the floor and all counter pieces.
    xml=b.xml().replace('material="tile" friction=".05 ',f'material="tile" friction="{d["floor_mu"]} ')
    # Native 3.3.7 flex elements use translational contact only. A mixed
    # condim=4 support can create history-dependent torsion rows in the
    # sparse element Jacobian. Retain both sliding directions and friction.
    xml=xml.replace('condim="4"','condim="3"')
    if c["task"]=="pile" and c.get("pile_solver","CG")=="CG":
        xml=xml.replace('iterations="35"', 'solver="CG" iterations="800"')
    m,v,xml=b.create(xml)
    assert not np.any(m.geom_condim>3)
    assert m.nflex==len(articles)
    return b,m,v,xml
