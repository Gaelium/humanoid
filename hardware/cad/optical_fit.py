"""F41b. Proposed passive optical package for the revised coupling. Units mm."""
import argparse
from functools import lru_cache
import json
from math import pi,radians
from pathlib import Path
import re
from tempfile import TemporaryDirectory

import cadquery as cq
import numpy as np

from robot.ledger import ROOT,atomic,hash_file
from robot.storage import Budget
from . import early_model,early_layout,pad64,inspect_fit,parts
from .parts import Part,annulus,box,shift,disk,mirror

HERE=Path(__file__).parent
OUT=ROOT/".local/fit/optical"
PUBLIC=HERE/"optical.json"
AXIS=parts.AXIS
R=21.30
TRACK=(19.8,22.8)
BACK=23.3


@lru_cache(maxsize=1)
def shoulder():
    return parts.driver().fuse(annulus(87.2,88.2,BACK,21.5)).clean()


def annuli():
    for name,x,color in (("input",87.10,"input"),("output",95.55,"output")):
        yield Part(name+"_label",shift(annulus(x,x+.1,TRACK[1],TRACK[0]),AXIS),color,density=1.4)


def boards():
    # The rear reader looks forward at the drive plate. Its tabs meet the
    # yoke at z = ±17.1. The front looks backward from the pinion cavity.
    for j,s in enumerate((1,-1)):
        mount=box((81.,AXIS-7.,17.10),(84.70,AXIS+7.,19.60))
        board=box((84.70,AXIS-7.,17.60),(85.70,AXIS+7.,22.90))
        for tag,b,d in (("tab",mount,1.24),("pcb",board,1.85)):
            yield Part(f"input_{tag}_{j}",mirror(b,s).translate((0.,(1-s)*AXIS,0.)),
                       "guide","keepout",density=d)
        outer=AXIS+s*R
        a,b=sorted((outer-s*1.7,outer+s*12.))
        board=box((97.05,a,-7.4),(98.05,b,7.4))
        a,b=sorted((outer+s*6.,outer+s*12.))
        post=box((98.05,a,-4.),(104.4,b,4.))
        yield Part(f"output_pcb_{j}",board,"guide","keepout",density=1.85)
        yield Part(f"output_post_{j}",post,"plate","keepout",density=1.24)
        for side,x,phase in (("input",85.70,pi/2.),("output",96.15,0.)):
            # Includes solder keepout. Long axis follows the tangent.
            chip=box((x,R-1.,-1.25),(x+.90,R+1.,1.25))
            for i,t in enumerate((-12.,0.,12.)):
                obj=disk(chip,phase+pi*j+radians(t))
                yield Part(f"{side}_reader_{j}_{i}",obj,"pin","keepout",mass_g=.02)


def placed(q,theta,travel,axial):
    items=early_model.placed(q,theta,travel,axial)
    plate=next(k for k in items if k.name=="drive_plate")
    plate.body=shift(disk(shoulder(),q/parts.tooth.R+theta),travel)
    for p in [*annuli(),*boards()]:
        p.body=shift(p.body,travel)
        items.append(p)
    return items


def negative(items):
    labels={p.name:p.body for p in items}
    v={}
    for name,s in (("input",1.),("output",-1.)):
        shifted=labels[name+"_reader_0_1"].translate((s*.58,0.,0.))
        v[name]=inspect_fit.overlap(shifted,labels[name+"_label"])
        assert v[name]>.3
    # Move the rear label 0.05 mm into the original rear plane.
    test=labels["input_label"].translate((.05,0.,0.))
    v["old_contact_mm2"]=inspect_fit.overlap(test,disk(parts.driver(),0.))/.05
    v["new_contact_mm2"]=inspect_fit.overlap(test,disk(shoulder(),0.))/.05
    target=pi*(TRACK[1]**2-TRACK[0]**2)
    assert abs(v["new_contact_mm2"]-target)<1.e-6
    assert abs(v["old_contact_mm2"]-pi*(21.5**2-TRACK[0]**2))<1.e-6
    return v


def export(items,folder):
    group=cq.Compound.makeCompound([p.body for p in items])
    path=folder/"opposed.step"
    cq.exporters.export(group,str(path))
    data,n=re.subn(r"'\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d'","'2026-12-13T00:00:00'",path.read_text())
    assert n==1
    atomic(path,data)
    loaded=cq.importers.importStep(str(path)).val()
    assert loaded.isValid() and len(loaded.Solids())==len(items)
    np.testing.assert_allclose(loaded.Volume(),group.Volume(),rtol=1.e-7)
    return pad64.exported(path)


def measure(folder):
    tests=[]
    for q,t,s,z in early_layout.POSES:
        items=placed(q,t,s,z)
        a=inspect_fit.check(items)
        data=a.pop("parts")
        if not tests:
            neutral=items
            mass=pad64.weigh("wrap",items)
            bounds={k:v for k,v in data.items() if k.startswith(("output_","input_","drive_plate"))}
            control=negative(items)
        print(q,t,s,a["pairs"],a["overlap_mm3"],flush=True)
        tests.append(dict(half_gap_mm=q,twist_rad=t,float_mm=s,axial=z,**a))
    passed=not any(m["overlap_mm3"] for m in tests)
    files={}
    if passed:
        files["assembly"]=export(neutral,folder)
        files["plate"]=pad64.export(shoulder(),"shoulder",folder)
    prior=json.loads(early_model.PUBLIC.read_text())
    sources={**prior["sha256"],**{str(f.relative_to(ROOT)):hash_file(f) for f in
             (early_model.PUBLIC,HERE/"early_model.py",Path(__file__),ROOT/"robot/package.py",ROOT/"robot/cad_load.py")}}
    return dict(passed=passed,threshold_mm3=inspect_fit.EPS,cadquery=cq.__version__,negative=control,
                poses=tests,dimensions=bounds,bodies=mass,prior_fixed_g=prior["bodies"]["fixed"]["g"],
                files=files,sha256=sources)


def main():
    cli=argparse.ArgumentParser()
    cli.add_argument("--publish",action="store_true")
    args=cli.parse_args()
    with Budget().reserve(240_000_000):
        OUT.mkdir(exist_ok=True,parents=True)
        with TemporaryDirectory(dir=OUT.parent) as path:
            folder=Path(path)
            data=measure(folder)
            value=json.dumps(data,sort_keys=True,indent=2,allow_nan=False)+"\n"
            value=value.replace(str(folder.relative_to(ROOT))+"/",str(OUT.relative_to(ROOT))+"/")
            if not data["passed"]:
                atomic(OUT/"rejected.json",value)
                raise SystemExit("Interference. See rejected.json")
            if PUBLIC.exists() and value!=PUBLIC.read_text():
                atomic(OUT/"recheck.json",value)
                raise SystemExit("Rebuild differs from published record")
            for p in folder.iterdir():
                dest=OUT/p.name
                if dest.exists() and hash_file(dest)!=hash_file(p):
                    raise ValueError("Local asset conflicts with previous fit")
            for p in folder.iterdir():
                dest=OUT/p.name
                if not dest.exists():
                    p.rename(dest)
            atomic(OUT/"measure.json",value)
            if args.publish and not PUBLIC.exists():
                atomic(PUBLIC,value)
            print("Verified",len(data["poses"]),"assemblies. Fixed grams",data["bodies"]["fixed"]["g"])


if __name__=="__main__":
    main()
