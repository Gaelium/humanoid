"""Recreate the F39f cold fit solids locally and verify the compact manifest."""
from pathlib import Path
import argparse
import json

import cadquery as cq
import numpy as np
from robot.storage import Budget,ROOT
from robot.ledger import atomic,hash_file
from . import access,stl_check,rack_check
from .inspect_fit import SCENES,evaluate,bounds
from .parts import PALETTE,assembly,Part
from .clearance import clearances

HERE=Path(__file__).parent
OUT=ROOT/".local"/"fit"/"cold"
PUBLIC=HERE/"fit.json"


def exports(path):
    """At zero gap and rotation the printed plates and tabs have axis-aligned faces."""
    result={}
    for step in (True,False):
        hand=assembly(0.,0.,step)
        for p in hand:
            if p.kind!="custom":
                continue
            name=p.name
            if name in ("1_stem","1_core","1_skin") or name.startswith("shoe_") and name!="shoe_0_pos":
                continue
            if name in ("0_core","0_skin"):
                name=("step" if step else "full")+name[1:]
            if name=="shoe_0_pos":
                name="shoe"
            if name in result:
                continue
            file=path/(name+".stl")
            target=bounds(p)
            offset=-target[0]
            body=p.body.translate(tuple(offset))
            assert body.isValid()
            ok=body.exportStl(str(file),tolerance=.004,angularTolerance=.07,relative=False,parallel=False)
            if not ok:
                raise ValueError(file.name)
            result[name]=dict(stl_check.validate(file,p.body.Volume(),target+offset),
                              copies=4 if name=="shoe" else 2 if name.startswith(("0_stem","step_","full_")) else 1,
                              file=str(file.relative_to(ROOT)),sha256=hash_file(file),bytes=file.stat().st_size)
            print(name,result[name]["facets"],"triangles")
    return result


def step_assembly(path):
    a=cq.Assembly(name="cold_trial")
    items=assembly(*SCENES[0])
    for p in items:
        rgb=bytes.fromhex(PALETTE[p.color][1:])
        a.add(p.body,name=p.name,color=cq.Color(*(v/255. for v in rgb)))
    dest=path/"hand.step"
    a.export(str(dest),mode="default",write_pcurves=False)
    print("Reading back assembly",dest.stat().st_size,"bytes")
    part=cq.importers.importStep(str(dest)).val()
    assert len(part.Solids())==len(items)
    assert all(s.isValid() for s in part.Solids())
    orig=sorted(v.body.Volume() for v in items)
    read=sorted(v.Volume() for v in part.Solids())
    np.testing.assert_allclose(read,orig,atol=1.e-4,rtol=1.e-7)
    return dict(file=str(dest.relative_to(ROOT)),solids=len(orig),bytes=dest.stat().st_size,sha256=hash_file(dest))


def assembled():
    poses=evaluate(SCENES)
    assert poses["passed"]
    # Repeat the first yoke geometry. The old clearances appear in the
    # public summary without duplicating the entire part inventory.
    before=evaluate(SCENES,recess=False)
    assert not before["passed"]
    for a,b in zip(before["poses"],poses["poses"],strict=True):
        assert a["overlap_mm3"] and all("yoke" in z[:2] for z in a["overlap_mm3"])
        b["prior_overlap_mm3"]=a["overlap_mm3"]
    for file in ("build.py","access.py","clearance.py","stl_check.py","rack_check.json","servo.json"):
        p=HERE/file
        poses["sha256"][str(p.relative_to(ROOT))]=hash_file(p)
    return poses


def manifest(out):
    print("Checking tooth coordinates and motor dimensions")
    poly=json.loads((HERE/"rack_check.json").read_text())
    assert poly==rack_check.manifest()
    assert json.loads((HERE/"servo.json").read_text())["step_mm"]==[45.2234,37.8,24.7234]
    dims=clearances()
    print("Smallest nominal running gap",min(dims.items(),key=lambda p:p[1]))
    out.mkdir(parents=True,exist_ok=True)
    reach=access.test()
    print("Clear insertion paths",len(reach))
    poses=assembled()
    print("Exporting assembly before tessellating individual solids")
    model=step_assembly(out)
    table=exports(out)
    poses.update(clearance_mm=dims,stl=table,step=model,access=reach,phase_hash=poly["asset"],
                 replay=".local/cad/bin/python -m hardware.cad.build")
    return poses


def reduced(d):
    # STEP embeds a generation timestamp. Keep the byte hash for this
    # local export but compare the round trip geometrically on another run.
    e=json.loads(json.dumps(d))
    e["step"].pop("sha256")
    e["step"].pop("bytes")
    return e


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--write",action="store_true",help="update the public geometric record")
    args=p.parse_args()
    with Budget().reserve(250_000_000):
        d=manifest(OUT)
        atomic(OUT/"checks.json",json.dumps(d,sort_keys=True,indent=2)+"\n")
        if args.write:
            atomic(PUBLIC,json.dumps(d,sort_keys=True,indent=2)+"\n")
        if reduced(json.loads(PUBLIC.read_text()))!=reduced(d):
            raise ValueError("CAD manifest differs, inspect local checks")
        print("Verified",len(d["stl"]),"STLs and",len(d["poses"]),"fit poses")


if __name__=="__main__":
    main()
