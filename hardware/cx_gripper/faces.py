"""Digital section study of two flush, serviceable R2 wear surfaces. No print or device commands."""
from itertools import combinations
import json
import math
import os
from pathlib import Path
import re
import sys
from zipfile import ZipFile, ZIP_DEFLATED

from .build import ROOT, check, digest

HERE = Path(__file__).resolve().parent
BASE = ROOT/".local/fit/cxskin01"
REF = ROOT/"hardware/cad/surface.json"
SEAL = "fde218f8aa09bc8aa73ec8cb682a157be3931ee428ff5afcfe6307b2ff132ddb"
OPTIONS = ("cap","continuous")
LAYERS = {"surface":(0.,.9),"attachment":(.9,1.)}


def volume(option,d0,d1):
    """Two straight lengths, a half annulus and the wider heel when present. Units mm³."""
    check(option in OPTIONS and 0. <= d0 < d1 <= 1.,"Layer")
    return ((24.*64.+(44.*104. if option == "continuous" else 0.))*(d1-d0)
            +32.*math.pi*((2.-d0)**2-(2.-d1)**2))


def reference():
    check(digest(REF) == SEAL,"Original R2 fit")
    src = json.loads(REF.read_bytes())
    for path,h in src["sha256"].items():
        check(digest(ROOT/path) == h,path)
    inputs = {k:src["variants"]["2"]["files"][k]["step"] for k in ("core","skin")}
    for item in inputs.values():
        path = ROOT/item["path"]
        check(path.resolve() == path and digest(path) == item["sha256"],str(path))
    return dict(witness=SEAL,inputs=inputs,sources={k:digest(HERE/k) for k in
                ("faces.py","FACES.md","blank_retention.csv","build.py")})


def one(body):
    check(body.isValid() and len(body.Solids()) == 1 and body.Volume() > 0.,"Invalid solid")
    return body.Solids()[0]


def band(option,d0,d1):
    import cadquery as cq
    from hardware.cad.parts import box
    expected = volume(option,d0,d1)
    item = (cq.Workplane("XY",origin=(0.,0.,-32.)).moveTo(170.,d0).lineTo(182.,d0)
            .threePointArc((184.-d0,2.),(182.,4.-d0)).lineTo(170.,4.-d0)
            .lineTo(170.,4.-d1).lineTo(182.,4.-d1).threePointArc((184.-d1,2.),(182.,d1))
            .lineTo(170.,d1).close().extrude(64.).val())
    if option == "continuous":
        item = item.fuse(box((126.,d0,-52.),(170.,d1,52.))).clean()
    part = one(item)
    check(abs(part.Volume()-expected) < 1.e-6,"Section disagrees with solid")
    return part


def study(folder,src):
    import cadquery as cq
    from hardware.cad.inspect_fit import EPS,overlap
    from hardware.cad.surface_pair import installed
    check(cq.__version__ == "2.6.1" and EPS == .001,"Engine or geometry tolerance changed")

    def opened(path):
        return one(cq.importers.importStep(str(path)).val())

    def same(a,b):
        common = overlap(a,b)
        err = abs(a.Volume()-common)+abs(b.Volume()-common)
        check(err < EPS,"Solid mismatch")
        return err

    def export(body,name):
        path = folder/(name+".step")
        check(not path.exists(),"Duplicate export")
        cq.exporters.export(body,str(path),exportType="STEP")
        return dict(volume_mm3=body.Volume(),sha256=digest(path),
                    roundtrip_error_mm3=same(body,opened(path)))

    core,skin = [opened(ROOT/src["inputs"][k]["path"]) for k in ("core","skin")]
    reference_error = [same(a,b) for a,b in zip((core,skin),installed(2),strict=True)]
    outputs = {"reference_core":export(core,"reference_core")}
    reports = {}
    for option in OPTIONS:
        pieces = {k:band(option,*d) for k,d in LAYERS.items()}
        whole = band(option,0.,1.)
        pieces["retained"] = one(skin.cut(whole).clean())
        layer = one(pieces["surface"].fuse(pieces["attachment"]).clean())
        assembly = one(pieces["retained"].fuse(layer).clean())
        body = dict(core=core,**pieces)
        overlaps = {a+"_"+b:overlap(body[a],body[b]) for a,b in combinations(body,2)}
        check(all(0. <= v < EPS for v in overlaps.values()),"Interference")
        misplaced = overlap(core,pieces["attachment"].translate((0.,.05,0.)))
        check(misplaced > 10.,"Missing displaced control")
        for key,part in pieces.items():
            name = option+"_"+key
            outputs[name] = export(part,name)
        check(abs(sum(v.Volume() for v in pieces.values())-skin.Volume()) < EPS,"Missing material")
        reports[option] = dict(layer_error_mm3=same(layer,whole),skin_error_mm3=same(assembly,skin),
                                overlaps_mm3=overlaps,overlap_at_0p05_mm_offset_mm3=misplaced,
                                replaceable_mm3=whole.Volume(),surface_mm3=pieces["surface"].Volume(),
                                attachment_mm3=pieces["attachment"].Volume(),
                                mass_change_g_per_01_g_cm3_of_surface=pieces["surface"].Volume()*.0001)
    return dict(sources=src,engine=cq.__version__,reference_error_mm3=reference_error,
                bodies=outputs,profiles=reports,units="mm",bench=False,approved=False)


def pack(folder):
    original = reference()
    folder.mkdir(mode=0o700,parents=True)
    report = study(folder,original)
    check(reference() == original,"Changed inputs")
    report_file = folder/"check.json"
    with report_file.open("x") as f:
        json.dump(report,f,indent=2,allow_nan=False,sort_keys=True)
        f.write("\n")
    files = [report_file,HERE/"FACES.md",HERE/"blank_retention.csv",*sorted(folder.glob("*.step"))]
    check(len(files)==10,"Missing STEP")
    target = folder/"R2-surfaces.zip"
    with ZipFile(target,"x",compression=ZIP_DEFLATED) as z:
        for path in files:
            z.write(path,path.name)
    with ZipFile(target) as z:
        check(z.testzip() is None and z.namelist() == [p.name for p in files],"Bad archive")
        for path in files:
            check(z.read(path.name) == path.read_bytes(),path.name)
    print(target,digest(target),report["profiles"],flush=True)


if __name__ == "__main__":
    from cx import cool
    args = sys.argv[1:]
    check(os.sched_getaffinity(0)=={28} and os.getpriority(os.PRIO_PROCESS,0)==15
          and os.environ.get("CUDA_VISIBLE_DEVICES")=="" and Path(sys.prefix)==ROOT/".local/cad"
          and re.fullmatch("face[0-9]{2}",args[-1]),"Use the isolated CAD environment")
    if len(args)==1:
        cool.MODULES += ("hardware.cx_gripper.faces",)
        sys.argv[1:] = ["--light","hardware.cx_gripper.faces","checked",*args]
        cool.main()
    else:
        target = BASE/args[-1]
        check(args==["checked",args[-1]] and target.resolve() == target and not target.exists(),"New study")
        pack(target)
