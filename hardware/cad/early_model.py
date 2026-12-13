"""F41a. Revised passive coupling. Keep the earlier 0.30 rad model intact."""
import argparse
from functools import lru_cache
import json
from math import sin
from pathlib import Path
from tempfile import TemporaryDirectory

import cadquery as cq
import numpy as np

from robot.ledger import ROOT,atomic,hash_file
from robot.storage import Budget
from . import early_layout as layout,inspect_fit,pad64,parts
from .parts import PIN,SHELL,box,cylinder,profile,mirror,disk,shift

HERE=Path(__file__).parent
OUT=ROOT/".local/fit/early"
PUBLIC=HERE/"early.json"


def recess(c):
    h=c["head"]
    end=c["end"]
    z=c["radius"]
    i,o=c["inner"],c["outer"]
    w=layout.CHANNEL/2.
    outline=[(-end,z-w),(-h,z-w),(-h,z-i),(h,z-i),(h,z-w),(end,z-w),
             (end,z+w),(h,z+w),(h,z+o),(-h,z+o),(-h,z+w),(-end,z+w)]
    return profile(88.8,layout.FLOOR,np.asarray(outline)*[1.,np.sign(c["offset"])])


@lru_cache(maxsize=1)
def output():
    assert parts.PIN==layout.PIN and parts.RSTOP==layout.RSTOP
    assert SHELL==layout.follower.SHELL and parts.tooth.R==layout.PITCH
    assert tuple(parts.pins()[:2])==tuple((0.,c["offset"]) for c in layout.tracks())
    result=cylinder(88.9,layout.BACK,SHELL)
    cuts=[recess(c) for c in layout.tracks()]
    for s in (-1.,1.):
        cuts.append(mirror(box((88.8,14.3,-layout.WINDOW),(layout.FLOOR,18.8,layout.WINDOW)),s))
    body=result.cut(*cuts,cylinder(88.8,91.6,layout.BORE),cylinder(88.8,95.7,5.1))
    return body.fuse(parts.gear())


def shoe(c,sign,p,axial):
    if abs(axial)>1.:
        raise ValueError("Exceeded axial play")
    half=layout.follower.WIDTH*.5
    x=layout.LID+.5*(1.+axial)*(layout.FLOOR-layout.LID-c["length"])
    y,t=sorted((sign*p["face"],sign*p["back"]))
    z=c["offset"]
    return box((x,y,z-half),(x+c["length"],t,z+half))


def placed(q,theta,travel,axial):
    if abs(theta)>layout.STOP:
        raise ValueError("Outside new stops")
    items=pad64.placed("wrap",q,theta,travel)
    turn=q/parts.tooth.R
    def carry(shape):
        return shift(disk(shape,turn),travel)
    names={p.name:p for p in items}
    names["drum_pinion"].body=carry(output())
    for j,c in enumerate(layout.tracks()):
        for sign in (1,-1):
            p=layout.pose(c,theta,sign)
            name=f"{j}_{'pos' if sign==1 else 'neg'}"
            names["shoe_"+name].body=carry(shoe(c,sign,p,axial))
            assert p["reserve"]>0. and p["start"]>=p["back"]
            a,b=sorted((sign*p["start"],sign*p["end"]))
            keepout=cq.Solid.makeCylinder(2.3,b-a,(parts.PX,a,c["offset"]),parts.B)
            names["spring_"+name].body=carry(keepout)
    return items


def rejection():
    h=layout.STOP+.005
    volumes=[]
    for angle in (-h,h):
        for y in (layout.RSTOP,-layout.RSTOP):
            pin=parts.spin(cylinder(87.2,layout.PIN_END,PIN,y,0.),angle)
            volumes.append(inspect_fit.overlap(output(),pin))
    assert min(volumes)>inspect_fit.EPS
    return dict(overtravel_rad=.005,stop_pin_overlap_mm3=volumes)


def evaluate(out):
    out.mkdir(exist_ok=True,parents=True)
    bounds=layout.clearances()
    bad=rejection()
    items=[]
    for q,t,s,z in layout.POSES:
        print("Early",q,t,s,z,flush=True)
        objects=placed(q,t,s,z)
        result=inspect_fit.check(objects)
        details=result.pop("parts")
        if not items:
            masses=pad64.weigh("wrap",objects)
            center={p.name:p.body for p in objects}
            neutral={k:v for k,v in details.items() if k.startswith(("drive_pin_","shoe_","spring_","drum_"))}
        assert result["pairs"]==820
        items.append(dict(half_gap_mm=q,twist_rad=t,float_mm=s,axial=z,**result))
    passed=not any(m["overlap_mm3"] for m in items)
    files={}
    if passed:
        for k in ("drum_pinion","shoe_0_pos"):
            files[k]=pad64.export(center[k],"early_"+k,out)
        # A spatial reference for the installed parts. Leave all springs and motors out of any physical fit.
        group=cq.Compound.makeCompound(list(center.values()))
        path=out/"reference.step"
        cq.exporters.export(group,str(path))
        import re
        content,n=re.subn(r"'\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d'","'2026-12-13T00:00:00'",path.read_text())
        assert n==1
        atomic(path,content)
        again=cq.importers.importStep(str(path)).val()
        assert len(again.Solids())==len(center) and again.isValid()
        np.testing.assert_allclose(again.Volume(),group.Volume(),rtol=1.e-7)
        files["reference"]=pad64.exported(path)
    fixed=pad64.weigh("wrap",pad64.placed("wrap",0.,0.,0.))["fixed"]["g"]
    inputs=[HERE/x for x in ("requirements.lock","parts.py","inspect_fit.py","pad64.py","pad64.json",
                            "strip_spec.py","strip.json","stl_check.py","early_layout.py","early_model.py")]
    inputs.extend(ROOT/"robot"/x for x in ("hub_cell.py","follower_fit.py","jaw_guide.py","tooth.py"))
    inputs.append(ROOT/"scripts/follower_trials.py")
    return dict(passed=passed,threshold_mm3=inspect_fit.EPS,cadquery=cq.__version__,tracks=layout.tracks(),
                bounds=bounds,negative=bad,poses=items,dimensions=neutral,bodies=masses,prior_fixed_g=fixed,
                files=files,sha256={str(p.relative_to(ROOT)):hash_file(p) for p in inputs})


def main():
    cli=argparse.ArgumentParser()
    cli.add_argument("--publish",action="store_true")
    args=cli.parse_args()
    with Budget().reserve(220_000_000):
        OUT.parent.mkdir(parents=True,exist_ok=True)
        with TemporaryDirectory(dir=OUT.parent) as path:
            folder=Path(path)
            data=evaluate(folder)
            value=json.dumps(data,sort_keys=True,indent=2,allow_nan=False)+"\n"
            value=value.replace(str(folder.relative_to(ROOT))+"/",str(OUT.relative_to(ROOT))+"/")
            OUT.mkdir(exist_ok=True)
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
