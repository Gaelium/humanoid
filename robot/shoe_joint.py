"""F40n. Allow the rigid end to move relative to its reinforced carrier."""
import xml.etree.ElementTree as ET

import numpy as np

from . import cad_load as cad,seat_flex as s,shield
from .seat_data import FLEX

TAGS=("al","ar","bl","br")
NAMES=("flex","swing","bank")
SHAPES=("pad","skin","strip","nose")
REGIONS=((126.,170.,52.),(170.,184.,32.))
STEPS=2048


def validate(c):
    spec=c["flexible"]
    if (not isinstance(spec,dict) or set(spec)!={"support","zeta"} or
            spec["support"] not in FLEX or spec["zeta"] not in (.05,.20) or
            c.get("shield")!="backed" or c.get("model")!="cycle" or
            not c.get("guide_sweep") or not c.get("check_descent") or c.get("outbound")):
        raise ValueError("Use a verified reinforced cycle and an isolated support profile")
    return spec


def unpack(node):
    """Read the explicit inertial before MuJoCo's principal-axis conversion."""
    raw=node.find("inertial")
    if raw is None or "fullinertia" not in raw.attrib:
        raise ValueError("Need an explicit full slide tensor")
    center=1000.*np.fromstring(raw.get("pos"),sep=" ")
    xx,yy,zz,xy,xz,yz=1.e9*np.fromstring(raw.get("fullinertia"),sep=" ")
    return float(raw.get("mass"))*1000.,center,np.array([[xx,xy,xz],[xy,yy,yz],[xz,yz,zz]])


def split(parent,tendons,tag,side,spec):
    """Keep the fastened tip's mass with the shoe, including its end hardware."""
    if parent.find("body") is not None or set(parent.attrib)!={"name"}:
        raise ValueError("Expected the original slide frame")
    full=unpack(parent)
    g,x,j=tip=s.shoe_metric(side)
    shield.change(parent,[full,(-g,x,-j)])
    child,_=s.attach(parent,tendons,tag,side,FLEX[spec["support"]],spec["zeta"])
    for kind in SHAPES:
        geom=parent.find(f"geom[@name='{tag}{kind}']")
        if geom is None:
            raise ValueError("Missing shoe geometry")
        parent.remove(geom)
        child.append(geom)
    if [g.get("name") for g in parent.findall("geom")]!=[tag+"stem"]:
        raise ValueError("Unexpected carrier geometry")
    for a,b in zip(full,cad.combine([unpack(parent),tip]),strict=True):
        np.testing.assert_allclose(a,b,atol=1.e-8,rtol=1.e-10)


def install(xml,spec):
    root=ET.fromstring(xml)
    tendons=root.find("tendon")
    if tendons is None:
        raise ValueError("Missing compliant drive")
    for tag in TAGS:
        split(root.find(f".//body[@name='{tag}finger']"),tendons,tag,int(tag[1]=="r"),spec)
    return ET.tostring(root,encoding="unicode")


def bounds(q):
    """Exact component bounds over the two enclosing boxes in each jaw's local frame.

    q = slide in m, swing about signed Z, bank about X. Rotation order is
    Rz then Rx in the product. Rotating the second hand frame pi about X
    maps both sides into this calculation. The extremum of a linear
    function on a centered box is a dot product of absolute coefficients.
    """
    move,a,b=np.moveaxis(q,-1,0)
    sn,cs=np.sin(a),np.cos(a)
    t,h=np.sin(b),np.cos(b)
    f=1000.*move
    center=f+25.*sn-5.*(cs*h-1.)
    dy=cs*h-1.
    large=correction=0.
    min_x=1.e5
    for start,end,span in REGIONS:
        mid=.5*(start+end)-130.
        length=.5*(end-start)
        # The local y offset spans -5 to 11 relative to the seat axis.
        extent=abs(f+sn*mid+dy*3.)+abs(sn)*length+abs(dy)*8.+abs(cs*t)*span
        error=abs((sn-a)*mid+dy*3.)+abs(sn-a)*length+abs(dy)*8.+abs(b-cs*t)*span
        least=130.+cs*mid-sn*h*3.-abs(cs)*length-abs(sn*h)*8.-abs(sn*t)*span
        large=np.maximum(large,extent)
        correction=np.maximum(correction,error)
        min_x=np.minimum(min_x,least)
    return center,large,correction,min_x-121.4


class Record:
    """Only temporary blocks of position and generalized contact load are retained."""
    def __init__(self,b,m,v,observed):
        self.v=v
        self.dt=b.dt
        self.K=1000.*np.linalg.inv(np.asarray(FLEX[b.flexible["support"]]))
        ids=np.array([[m.joint(t+k).id for k in NAMES] for t in TAGS])
        self.q=m.jnt_qposadr[ids]
        self.dof=m.jnt_dofadr[ids]
        self.x=np.empty((STEPS,4,3))
        self.f=np.empty_like(self.x)
        self.watch=np.unique([m.geom(t).id for t in ("acarrier","afront","bguide","bfront")])
        self.shoes={m.geom(t+k).id for t in TAGS for k in ("pad","strip","nose")}
        self.any_panel=np.zeros(m.ngeom,dtype=bool)
        self.any_panel[self.watch]=True
        self.peak=observed["shoe_flex"]={}
        self.count=0
        self.phase=None
        self.warnings=v.warning.number
        self.positions=v.qpos
        self.loads=v.qfrc_constraint
        self.total=0

    def observe(self,stage,t,events):
        if self.phase!=stage or self.count==STEPS:
            self.flush(events)
        self.phase=stage
        if not self.count:
            self.t=t
        i=self.count
        p=self.positions[self.q]
        if (not np.isfinite(p).all() or self.warnings.any() or self.v.time<t or
                np.max(abs(p*s.SCALE))>.010):
            events.setdefault("seat_instability",t)
            return False
        self.x[i]=p
        self.f[i]=self.loads[self.dof]
        if not np.isfinite(self.f[i]).all():
            events.setdefault("seat_instability",t)
            return False
        self.count+=1
        self.total+=1
        # Contact indices still name the step that produced qfrc_constraint.
        geoms=self.v.contact.geom
        if self.any_panel[geoms].any():
            for u,w in geoms:
                if ((self.any_panel[u] and w in self.shoes) or
                    (self.any_panel[w] and u in self.shoes)):
                    events.setdefault("shoe_cover",t)
        return True

    def flush(self,events):
        if not self.count:
            return
        q=self.x[:self.count]
        f=self.f[:self.count]
        u=q*s.SCALE
        energy=500.*np.sum((u@self.K)*u,axis=-1)
        center,edge,error,gap=bounds(q)
        score=self.peak.setdefault(self.phase,{})
        where=np.flatnonzero(np.max(error,axis=1)>.025)
        if len(where):
            events.setdefault("shoe_linear",self.t+(where[0]+1)*self.dt)
        for j,tag in enumerate(TAGS):
            stats=score.setdefault(tag,dict(samples=0))
            stats["samples"]+=self.count
            # The positions are post-integration. Forces use the incoming state.
            for key,y in (("angle_deg",np.rad2deg(abs(q[:,j,1:])).max(axis=-1)),
                          ("general_mm",1000.*abs(u[:,j]).max(axis=-1)),("energy_mJ",energy[:,j]),
                          ("center_mm",abs(center[:,j])),("edge_mm",edge[:,j]),("linear_mm",error[:,j]),
                          ("normal_N",abs(f[:,j,0])),("swing_Nm",abs(f[:,j,1])),("bank_Nm",abs(f[:,j,2]))):
                k=int(y.argmax())
                if key not in stats or y[k]>stats[key]:
                    stats[key]=float(y[k])
                    if key in ("edge_mm","normal_N"):
                        stats[key+"_at_s"]=self.t+(k+(key=="edge_mm"))*self.dt
            stats["bound_mm"]=min(stats.get("bound_mm",1.e6),float(gap[:,j].min()))
            stats["over_1mm"]=stats["edge_mm"]>1.
            stats["over_36N"]=stats["normal_N"]>36.
        self.count=0
