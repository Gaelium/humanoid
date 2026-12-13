"""F40e. Independent cold-fit test of a two-height shield and reduced rack tab."""
import argparse
from functools import lru_cache
from pathlib import Path
from tempfile import TemporaryDirectory
import json
import cadquery as cq
import numpy as np

from robot.ledger import ROOT,hash_file,atomic
from robot.storage import Budget
from . import board_fit,inspect_fit,early_layout,pad64,optical_fit,parts

HERE=Path(__file__).parent
OUT=ROOT/".local/fit/relief"
PUBLIC=HERE/"relief.json"
GAP=.35
ALLOW=.20


def across(profile,half):
    path=cq.Wire.makePolygon([cq.Vector(x,-half,z) for x,z in profile],close=True)
    return cq.Solid.extrudeLinear(path,[],cq.Vector(0.,2.*half,0.))


@lru_cache(maxsize=2)
def bracket(trim):
    original=parts.bracket()
    if not trim:
        return original
    tool=across([(104.4,-24.2),(107.4,-22.8),(136.,-22.8),(136.,-30.),(104.4,-30.)],19.)
    return original.cut(tool).clean()


@lru_cache(maxsize=1)
def lower():
    return across([(87.2,-26.4),(108.4,-26.4),(108.4,-23.8),(121.4,-23.8),
                   (121.4,-23.2),(107.8,-23.2),(107.8,-25.8),(87.2,-25.8)],82.)


def shape(trim,q,side,offset):
    return parts.shift(parts.mirror(parts.shift(bracket(trim),q),side),offset)


def placed(q,t,s,z):
    items=board_fit.placed(q,t,s,z)
    for j,side in enumerate((1,-1)):
        stem=next(p for p in items if p.name==f"{j}_stem")
        old=shape(False,q,side,s)
        np.testing.assert_allclose(stem.body.Center().toTuple(),old.Center().toTuple(),atol=1.e-6)
        assert abs(stem.body.Volume()-old.Volume())<.001
        stem.body=shape(True,q,side,s)
        shield=parts.shift(parts.mirror(lower(),side),s)
        items.append(parts.Part(f"cover_{j}",shield,"plate",density=1.20))
    return items


def clearance(items,j,inward):
    sign=1 if j==0 else -1
    cover=next(p for p in items if p.name==f"cover_{j}")
    moved=cover.body.translate((0.,0.,sign*inward))
    box=inspect_fit.bounds(cover)+[0.,0.,sign*inward]
    def rough(p):
        b=inspect_fit.bounds(p)
        delta=np.maximum(np.maximum(box[0]-b[1],b[0]-box[1]),0.)
        return float(np.linalg.norm(delta))
    best=1.e9
    limiting=""
    checked=0
    # Inter-body distance is bounded below by that between enclosing boxes.
    for r,p in sorted(((rough(p),p) for p in items if p is not cover),key=lambda pair:pair[0]):
        if r>best+1.e-6:
            break
        checked+=1
        distance=moved.distance(p.body)
        if distance<best:
            limiting=p.name
            best=distance
    return dict(mm=round(float(best),7),nearest=limiting,checks=checked)


def negative():
    old=bracket(False)
    # Each uncut tab enters the horizontal front plate.
    return [round(inspect_fit.overlap(parts.mirror(old,k),parts.mirror(lower(),k)),6)
            for k in (1,-1)]


def holes():
    old=bracket(False)
    new=bracket(True)
    # Rack bores lie completely before the ramp. Cylindrical block
    # clearances and their conical seats lie entirely above the cut.
    rack_clear=104.4-(parts.TOOTH+2.6)
    block_clear=22.8-(max(abs(z) for y,z in parts.FASTEN)+2.8)
    delta=old.cut(new)
    removed=inspect_fit.bounds(parts.Part("waste",delta,"finger"))
    assert min(rack_clear,block_clear)>1.9
    np.testing.assert_allclose(removed[:,[0,2]],[[104.4,-24.2],[121.4,-22.8]],atol=.0001)
    assert abs(delta.Volume()-(old.Volume()-new.Volume()))<.0001
    return dict(removed_mm3=delta.Volume(),bounds_mm=removed.round(5).tolist(),
                rack_margin_mm=rack_clear,block_margin_mm=block_clear)


def build(folder):
    cut=holes()
    control=negative()
    assert min(control)>1.
    checks=[]
    for q,t,s,z in early_layout.POSES:
        items=placed(q,t,s,z)
        fit=inspect_fit.check(items)
        del fit["parts"]
        if not checks:
            neutral=items
            weights=pad64.weigh("wrap",items)
        test=dict(half_gap_mm=q,twist_rad=t,float_mm=s,axial=z,**fit,
                  nominal=[clearance(items,j,0.) for j in (0,1)],
                  inward=[clearance(items,j,ALLOW) for j in (0,1)])
        checks.append(test)
        print(q,t,s,len(items),[d["mm"] for d in test["nominal"]+test["inward"]],flush=True)
    ok=all(not q["overlap_mm3"] and min(a["mm"] for a in q["nominal"])>=GAP-1.e-6 and
           min(a["mm"] for a in q["inward"])>=GAP-ALLOW-1.e-6 for q in checks)
    files={}
    for name,body in (("original",bracket(False)),("taper",bracket(True)),("shield",lower())):
        files[name]=pad64.export(body,name,folder)
    if ok:
        assembly=optical_fit.export(neutral,folder)
        path=folder/"hand.step"
        (folder/"opposed.step").rename(path)
        assert hash_file(path)==assembly["sha256"]
        files["assembly"]=pad64.exported(path)
    old=json.loads(board_fit.PUBLIC.read_text())
    sources={**old["sha256"],**{str(p.relative_to(ROOT)):hash_file(p)
                               for p in (board_fit.PUBLIC,Path(__file__))}}
    return dict(passed=ok,prior_interference_mm3=control,prior_bodies=old["bodies"],bodies=weights,
                poses=checks,cut=cut,shield_mm3=lower().Volume(),threshold_mm3=inspect_fit.EPS,
                version=cq.__version__,files=files,sha256=sources)


def main():
    cli=argparse.ArgumentParser()
    cli.add_argument("--publish",action="store_true")
    args=cli.parse_args()
    with Budget().reserve(320_000_000):
        OUT.mkdir(parents=True,exist_ok=True)
        with TemporaryDirectory(dir=OUT.parent) as path:
            folder=Path(path)
            data=build(folder)
            value=json.dumps(data,sort_keys=True,indent=2,allow_nan=False)+"\n"
            value=value.replace(str(folder.relative_to(ROOT))+"/",str(OUT.relative_to(ROOT))+"/")
            if PUBLIC.exists() and PUBLIC.read_text()!=value:
                atomic(OUT/"recheck.json",value)
                raise SystemExit("Rebuild differs")
            for file in folder.iterdir():
                target=OUT/file.name
                if target.exists() and hash_file(file)!=hash_file(target):
                    raise SystemExit("Existing asset preserved at "+str(target))
                if not target.exists():
                    file.rename(target)
            atomic(OUT/"fit.json",value)
            if args.publish and not PUBLIC.exists():
                atomic(PUBLIC,value)
            print("Internal fit",data["passed"],hash_file(OUT/"fit.json"))


if __name__=="__main__":
    main()
