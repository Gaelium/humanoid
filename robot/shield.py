"""F40h. Independent collision and inertia changes on the two 155 mm hand assemblies."""
import xml.etree.ElementTree as ET

import numpy as np

from . import cad_load as cad, rim_clearance
from .relief_data import MOMENTS


def validate(c):
    if c.get("build_mass") not in ("guard","margin") or c["shield"] not in ("split","profile","fitted","backed"):
        raise ValueError("A paired guide and full old enclosure are required")
    if c.get("cover_probe"):
        raise ValueError("Do not apply the old single-box observer to the new housing")
    return c["shield"]


def component(key,data=MOMENTS):
    d=data[key]
    return d["g"],np.array(d["mm"]),np.array(d["g_mm2"])


def change(node,parts):
    old=node.find("inertial")
    if old is None:
        raise ValueError("Expected a prior inertial")
    node.remove(old)
    cad.inertia(node,cad.combine(parts))


def weights(wrist,tag,level,data=MOMENTS):
    margin=level=="margin"
    for i,key in enumerate("lr"):
        parts=[component("slide"+str(i),data)]
        if margin:
            parts.append(cad.box(10.,[124.,8.*(1-2*i),0.],[8.,6.,15.]))
        change(wrist.find(f".//body[@name='{tag}{key}finger']"),parts)
    ratio=float(wrist.find(f"geom[@name='{tag}palm']").get("mass"))/.365
    hand,drive=cad.stationary(level,ratio)
    drive[0]=component("fixed",data)
    if tag=="b":
        change(wrist.find("body[@name='bsled']"),drive)
    else:
        change(wrist,hand+drive)


def install(xml,level,profile):
    root=ET.fromstring(xml)
    heights=(26.,26.) if profile=="split" else (26.4,23.8)
    for tag in "ab":
        wrist=root.find(f".//body[@name='{tag}wrist']")
        if profile=="fitted":
            weights(wrist,tag,level)
        if profile=="backed":
            from .backed_data import MOMENTS as reinforced
            weights(wrist,tag,level,reinforced)
        name="bguide" if tag=="b" else "acarrier"
        holder=wrist.find("body[@name='bsled']") if tag=="b" else wrist
        old=holder.find(f"geom[@name='{name}']")
        if old is None or old.get("type")!="box":
            raise ValueError("Missing single guide envelope")
        front=ET.Element("geom",old.attrib.copy())
        front.set("name",tag+"front")
        holder.insert(list(holder).index(old)+1,front)
        for geom,x0,x1,z in ((old,87.2,108.4,heights[0]),(front,108.4,121.4,heights[1])):
            geom.set("pos",cad.fmt([.0005*(x0+x1),0.,0.]))
            geom.set("size",cad.fmt([.0005*(x1-x0),.082,.001*z]))
            # Inertia is explicit. Split the legacy drawing mass for the XML.
            geom.set("mass",f"{float(geom.get('mass'))*(x1-x0)/34.2:.16g}")
    return ET.tostring(root,encoding="unicode")


class Sweep(rim_clearance.Sweep):
    """Bound the closest approach to the union in a common rigid frame."""
    def __init__(self,m,v,article,length):
        super().__init__(m,v,article,length)
        a,b=m.geom("bguide"),m.geom("bfront")
        if (a.bodyid[0]!=b.bodyid[0] or not np.allclose(a.quat,[1.,0.,0.,0.])
                or not np.allclose(a.quat,b.quat)):
            raise ValueError("Both boxes must share the same nonrotated local frame")
        self.offset=b.pos-a.pos
        self.end=b.size
        np.testing.assert_allclose(self.offset,[a.size[0]+b.size[0],0.,0.],rtol=0.,atol=1.e-9)

    def test(self,grow):
        from .cover_probe import union
        a=self.data[:self.count]
        n=a[:,4:]
        x=a[:,1:4]
        pad=np.array([0.,0.,grow])
        rear=rim_clearance.bounds(x,n,self.half+pad,self.r,self.h)
        front=rim_clearance.bounds(x-self.offset,n,self.end+pad,self.r,self.h)
        out=union(rear,front,a[:,0])
        winner=(rear if out["upper_part"]=="rear" else front).copy()
        winner.update(closest_s=out["upper_s"],lower_mm=out["lower_mm"],lower_s=out["lower_s"],
                      lower_index=round(np.searchsorted(a[:,0],out["lower_s"])),
                      lower_part=out["lower_part"],upper_part=out["upper_part"],
                      uncertainty_um=out["uncertainty_um"],rear=rear,front=front)
        return winner

    def result(self):
        if not self.count:
            return dict(samples=0)
        out=self.test(0.)
        out["outer"]=self.test(.0002)
        out["outer"]["events"]=rim_clearance.flags(out["outer"],.002)
        return out
