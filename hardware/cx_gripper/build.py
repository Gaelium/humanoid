"""Export and independently read the passive gripper solids, plates and mesh files."""
from hashlib import sha256
from itertools import combinations
import json
import os
from pathlib import Path
import re
import sys
from xml.etree import ElementTree as et
from zipfile import ZIP_DEFLATED,ZipFile

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
OUT = ROOT/".local/fit/cxgrip01"
CORE = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
TYPES = """<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>
</Types>"""
REL = """<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
<Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>
</Relationships>"""


def check(value,message):
    if not value:
        raise ValueError(message)


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def bounds(shape):
    b = shape.BoundingBox()
    return [[b.xmin,b.ymin,b.zmin],[b.xmax,b.ymax,b.zmax]]


def size(shape):
    import numpy as np
    lo,hi = bounds(shape)
    return np.array(hi)-lo


def mesh(shape,target):
    import numpy as np
    from hardware.cad import stl_check
    p = shape.translate(tuple(-v for v in bounds(shape)[0]))
    check(p.exportStl(str(target),.008,.085,relative=False,parallel=False),"STL export failed")
    seen = stl_check.validate(target,shape.Volume(),[[0,0,0],size(shape)])
    fields = np.fromfile(target,dtype=stl_check.FACET,offset=84)
    points,order = np.unique(fields["vertices"].reshape(-1,3),axis=0,return_inverse=True)
    indices = order.reshape(-1,3)
    # A single connected triangle component is required, in addition to the fan tests.
    adjacency = [set() for _ in points]
    for a,b,c in indices:
        adjacency[a].update((b,c))
        adjacency[b].update((a,c))
        adjacency[c].update((a,b))
    todo,found = [0],set()
    while todo:
        key = todo.pop()
        if key not in found:
            found.add(key)
            todo.extend(adjacency[key]-found)
    check(len(found) == len(points),"Disconnected mesh")
    return dict(seen,sha256=digest(target),solid_cm3=round(shape.Volume()*.001,5)),(points,indices)


def plate(path,order,meshes):
    """Single bed per file, in mm. No process, heater, motor or G-code settings."""
    import numpy as np
    root = et.Element("model",{"unit":"millimeter","xmlns":CORE,"xml:lang":"en-US"})
    et.SubElement(root,"metadata",name="Title").text = "Passive gripper / "+path.stem
    resources = et.SubElement(root,"resources")
    placement = et.SubElement(root,"build")
    table = {}
    for i,key in enumerate(dict.fromkeys(order),1):
        table[key] = str(i)
        obj = et.SubElement(resources,"object",id=str(i),type="model",name=key)
        model = et.SubElement(obj,"mesh")
        pts,index = meshes[key]
        vert = et.SubElement(model,"vertices")
        for x,y,z in pts:
            et.SubElement(vert,"vertex",x=str(float(x)),y=str(float(y)),z=str(float(z)))
        triangles = et.SubElement(model,"triangles")
        for a,b,c in index:
            et.SubElement(triangles,"triangle",v1=str(a),v2=str(b),v3=str(c))
    left = 5.
    for key in order:
        et.SubElement(placement,"item",objectid=table[key],transform=f"1 0 0 0 1 0 0 0 1 {left:.6f} 5 0")
        left += float(meshes[key][0][:,0].max())+8.
    with ZipFile(path,"x",compression=ZIP_DEFLATED) as out:
        out.writestr("[Content_Types].xml",TYPES)
        out.writestr("_rels/.rels",REL)
        out.writestr("3D/3dmodel.model",et.tostring(root,encoding="utf-8",xml_declaration=True))
    # Reopen the package and recover actual triangle indices and placements.
    with ZipFile(path) as z:
        check(not z.testzip() and et.fromstring(z.read("_rels/.rels"))[0].get("Target") == "/3D/3dmodel.model",
              "Invalid plate archive")
        doc = et.fromstring(z.read("3D/3dmodel.model"))
    ns = {"":CORE}
    check(doc.get("unit") == "millimeter","Unexpected unit")
    objects = {item.get("id"):item for item in doc.findall("resources/object",ns)}
    max_x = max_y = 0.
    for item,key in zip(doc.findall("build/item",ns),order,strict=True):
        obj = objects[item.get("objectid")]
        check(obj.get("name") == key,"Plate part changed")
        for query,labels,ref in (("vertices/vertex",("x","y","z"),meshes[key][0]),
                                 ("triangles/triangle",("v1","v2","v3"),meshes[key][1])):
            values = [[float(v.get(k)) for k in labels] for v in obj.findall("mesh/"+query,ns)]
            np.testing.assert_array_equal(values,ref)
        transform = np.array(list(map(float,item.get("transform").split()))).reshape(4,3)
        np.testing.assert_array_equal(transform[:3],np.eye(3))
        pts = meshes[key][0]+transform[3]
        x,y,z0 = pts.min(axis=0)
        check(abs(z0) < 1.e-5 and y >= 4.99 and x >= max_x+4.99,"Plate placement failed")
        max_x = float(pts[:,0].max())
        max_y = max(max_y,float(pts[:,1].max()))
    check(max_x <= 169.001 and max_y <= 117.001,"Unexpected bed size")
    return dict(items=order,sha256=digest(path),width_mm=round(max_x-5,3),depth_mm=round(max_y-5,3))


def read_step(path,bodies):
    import cadquery as cq
    import numpy as np
    compound = cq.Compound.makeCompound([p for _,p in bodies])
    cq.exporters.export(compound,str(path),exportType="STEP")
    restored = [solid for group in cq.importers.importStep(str(path)).vals() for solid in group.Solids()]
    check(len(restored) == len(bodies) and all(s.isValid() for s in restored),"STEP readback failed")
    def signature(p):
        return [p.Volume(),*p.Center().toTuple(),*sum(bounds(p),[])]
    def arrange(items):
        return sorted(map(signature,items),key=lambda v:(round(v[0],3),round(v[1],3)))
    np.testing.assert_allclose(arrange(restored),arrange([p for _,p in bodies]),rtol=0.,atol=1.e-5)
    return dict(sha256=digest(path),parts=[dict(name=n,volume_mm3=round(s.Volume(),5)) for n,s in bodies])


def inspect(parts):
    from hardware.cad import inspect_fit, surface_pair
    from . import model as m
    import numpy as np
    # Reorient the earlier passive, unslotted contact shape into this jig's coordinates.
    standard = surface_pair.contour(2).rotate((0,0,0),(1,1,1),-120.).translate((0,0,-100))
    out = {}
    for name,(h,n) in m.PROFILES.items():
        jaw = parts["jaw_"+name]
        active = jaw.intersect(m.box(-1,30,-60,60,26,86))
        trim = m.box(-1,30,-h/2,h/2,26,70).fuse(m.box(-1,30,-n/2,n/2,70,86))
        reference = standard.intersect(trim)
        target = m.active_volume(name)
        np.testing.assert_allclose([active.Volume(),reference.Volume(),inspect_fit.overlap(active,reference)],
                                   target,rtol=0.,atol=1.e-5)
        np.testing.assert_allclose(size(active),[16,h,58],atol=1.e-6)
        np.testing.assert_allclose(size(jaw),[26,104,84],atol=1.e-6)
        out[name] = dict(heel_mm=h,nose_mm=n,matched_mm3=round(target,6))
    # Check actual solid intersections at end stops, instrumented gaps and intermediate positions.
    tests,peak,poses = 0,0.,0
    for name in m.PROFILES:
        for gap in (0.,1.,18.,36.,64.,92.,104.):
            bodies = dict(m.assembled(parts,gap,name))
            for a,b in combinations(bodies.values(),2):
                volume = inspect_fit.overlap(a,b)
                peak = max(peak,volume)
                check(volume <= inspect_fit.EPS,"Positive-volume overlap")
                tests += 1
            a,b = bodies["jaw_left"],bodies["jaw_right"]
            np.testing.assert_allclose(a.distance(b),gap,atol=1.e-6)
            if gap in (36.,92.):
                for sign in ("left","right"):
                    stop = bodies["stop_"+str(int(gap))+"_"+sign]
                    check(stop.distance(bodies["jaw_"+sign]) < 1.e-6 and
                          stop.distance(bodies["tray"]) < 1.e-6,"Aperture stop does not seat")
            poses += 1
    # A 0.5 mm outward overtravel must be caught by the end wall, or by each prescribed spacer.
    rejects = {}
    for gap in (36,92,104):
        b = dict(m.assembled(parts,gap))
        s = b.get(f"stop_{gap}_right",b["tray"])
        vol = inspect_fit.overlap(b["jaw_right"].translate((.5,0,0)),s)
        check(vol > 1.,"Missing physical end boundary in CAD")
        rejects[gap] = vol
    for key,c in m.CLEAR.items():
        tray = parts["tray_"+key]
        b = dict(m.assembled(parts,36,clearance=key))
        right = b["jaw_right"]
        check(inspect_fit.overlap(tray,right.translate((0,c-.01,0))) < inspect_fit.EPS and
              inspect_fit.overlap(tray,right.translate((0,c+.05,0))) > 1.,"Guide witness failed")
    # Independently check the calibration channels by testing the key at both sides.
    start = 3.6
    for c in m.CLEAR.values():
        key = parts["key"].translate((start+c,3,m.FLOOR))
        for sign in (-1.,1.):
            check(inspect_fit.overlap(parts["coupon"],key.translate((sign*(c-.01),0,0))) < inspect_fit.EPS and
                  inspect_fit.overlap(parts["coupon"],key.translate((sign*(c+.05),0,0))) > 1.,
                  "Guide coupon no longer matches")
        start += 16.+2.*c+3.6
    return dict(matched=out,checks=tests,poses=poses,max_intersection_mm3=peak,
                rejected_half_mm=rejects,guide_limits=list(m.CLEAR.values()))


def generate(target):
    from . import model as m
    check(m.cq.__version__=="2.6.1","Use the existing locked CAD interpreter")
    check(target.parent == OUT and target.resolve() == target and not target.exists(),"New destination required")
    target.mkdir(mode=0o700,parents=True)
    for sub in ("parts","plates","reference"):
        (target/sub).mkdir()
    parts = m.pieces()
    checks = inspect(parts)
    print("Active contact shapes and aperture references verified",checks["poses"],flush=True)
    stls,meshes = {},{}
    for key,shape in parts.items():
        stls[key],meshes[key] = mesh(shape,target/"parts"/(key+".stl"))
    plates = {k:plate(target/"plates"/(k+".3mf"),names,meshes) for k,names in m.PLATES.items()}
    models = {}
    for k,(name,gap) in {"broad36":("broad",36.),"broad92":("broad",92.),"broad104":("broad",104.),
                         "slim36":("slim",36.),"seat36":("wide_seat",36.),"medium36":("medium",36.)}.items():
        models[k] = read_step(target/"reference"/(k+".step"),m.assembled(parts,gap,name))
    # 40% effective filled volume, 1.24 g/cm3, 15% waste. Upper case assumes full density.
    def estimate(names):
        volume = sum(stls[n]["solid_cm3"] for n in names)
        def amount(fraction):
            g = volume*1.24*fraction*1.15
            return dict(g=round(g,1),usd_before_tax=round(g*.022,2),usd_including_8pct=round(g*.022*1.08,2))
        return dict(solid_cm3=round(volume,3),working=amount(.40),solid=amount(1.))
    estimates = {k:estimate(n) for k,n in m.PLATES.items()}
    estimates["reference_set"] = estimate([n for k,order in m.PLATES.items() if k[:1].isdigit() for n in order])
    sources = ["hardware/cx_gripper/model.py","hardware/cx_gripper/build.py","hardware/cad/stl_check.py",
               "hardware/cad/inspect_fit.py","hardware/cad/surface_pair.py","robot/short_end.py"]
    proof = dict(version="cxgrip01",units="mm",cadquery=m.cq.__version__,physical_tests=0,hardware_operation=False,
                 inputs={k:digest(ROOT/k) for k in sources},checks=checks,stl=stls,plates=plates,step=models,
                 estimates=estimates)
    with (target/"verification.json").open("x") as stream:
        json.dump(proof,stream,indent=2,allow_nan=False,sort_keys=True)
    print("Verified STL / 3MF / STEP",len(stls),len(plates),len(models),estimates["reference_set"],flush=True)


if __name__ == "__main__":
    from cx import cool
    args = sys.argv[1:]
    check(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15
          and os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.prefix) == ROOT/".local/cad"
          and re.fullmatch(r"kit[0-9]{2}",args[-1]),"Isolated CAD environment required")
    if len(args) == 1:
        cool.MODULES += ("hardware.cx_gripper.build",)
        sys.argv[1:] = ["--light","hardware.cx_gripper.build","checked",*args]
        cool.main()
    else:
        check(args == ["checked",args[-1]],"Unexpected arguments")
        generate(OUT/args[-1])
