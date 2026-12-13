"""Unpowered slide-fit strip, cap and controls. No springs or moving motor."""
import argparse
from itertools import combinations
import json
from math import isclose
from pathlib import Path
import cadquery as cq
import numpy as np

from robot.storage import Budget,ROOT
from robot.ledger import atomic,hash_file
from . import stl_check
from .inspect_fit import overlap
from .strip_spec import (fit,BASE,WALL,ROOF,CAP,LEDGE,BOARD,BLOCKS,EPS,ANGLES,
                         channels,pose,slot)

HERE=Path(__file__).parent
OUT=ROOT/".local/fit/follower"
PUBLIC=HERE/"strip.json"


def section(points,z,height):
    wire=cq.Wire.makePolygon([cq.Vector(float(x),float(y),z) for x,y in points],close=True)
    return cq.Solid.extrudeLinear(wire,[],cq.Vector(0.,0.,height))


def block(dim,x=0.,y=0.,z=0.):
    a,b,c=dim
    return cq.Solid.makeBox(a,b,c,(float(x-.5*a),float(y-.5*b),float(z)))


def strip(tracks):
    body=section(BOARD,0.,ROOF)
    body=body.cut(block((40.-2.*LEDGE,44.,1.),0.,21.,BASE+WALL))
    body=body.cut(*[section(slot(ch),BASE,6.) for ch in tracks]).clean()
    lid=section(BOARD,ROOF,CAP)
    return body,lid


def bounds(s):
    b=s.BoundingBox()
    return np.array([[b.xmin,b.ymin,b.zmin],[b.xmax,b.ymax,b.zmax]])


def check_tracks(body,lid,tracks):
    def test(a,b,expected=0.):
        observed=overlap(a,b)
        if abs(observed-expected)>EPS:
            raise ValueError(f"Solid intersection {observed} expected {expected}")
        return round(observed,6)
    test(body,lid)
    cases=[]
    for ch in tracks:
        # A full-depth rectangular plug must fill each straight section.
        # A 20 µm wider plug must hit both walls, checking dimensions in the solid.
        y=ch["center"]
        witnesses=[]
        for x in (-9.,9.):
            for dw in (0.,.02):
                plug=block((2.,fit.CHANNEL+dw,WALL),x,y,BASE)
                witnesses.append(test(body,plug,2.*dw*WALL))
        angles=[]
        for theta in ANGLES:
            coords=pose(ch,theta)
            pin=cq.Solid.makeCylinder(fit.PIN,fit.DEPTH-.16,(*coords["pin"],BASE+.16))
            t,h=ch["thickness"],ch["length"]
            shoes=[block((t,fit.WIDTH,h),x,y,BASE+.5*(fit.DEPTH-h))
                   for x in coords["shoe_centers"]]
            checks=0
            for a,b in combinations([body,lid,pin,*shoes],2):
                if a is body and b is lid:
                    continue
                test(a,b)
                checks+=1
            angles.append(dict(radians=theta,checked=checks,pin_mm=coords["pin"],
                               shoe_mm=coords["shoe_centers"]))
        wide=block(BLOCKS["wide_reject"],9.,y,BASE)
        control=test(body,wide,.15*1.50*WALL)
        roof={}
        for tag in ("depth_short","depth_flush","depth_reject"):
            gauge=block(BLOCKS[tag],9.,y,BASE)
            test(body,gauge)
            roof[tag]=test(lid,gauge,2.1 if tag=="depth_reject" else 0.)
        cases.append(dict(channel=ch,poses=angles,witnesses_mm3=witnesses,
                          width_control_mm3=control,depth_control_mm3=roof))
    return cases


def meta(p):
    return dict(file=str(p.relative_to(ROOT)),bytes=p.stat().st_size,sha256=hash_file(p))


def export(out,name,body):
    if not body.isValid() or len(body.Solids())!=1:
        raise ValueError(name)
    body=body.translate(tuple(-bounds(body)[0]))
    target=bounds(body)
    volume=body.Volume()
    step=out/(name+".step")
    cq.exporters.export(body,str(step))
    restored=cq.importers.importStep(str(step)).val()
    assert restored.isValid() and len(restored.Solids())==1
    assert isclose(restored.Volume(),volume,abs_tol=1.e-6)
    np.testing.assert_allclose(bounds(restored),target,atol=1.e-6,rtol=0.)
    assert abs(overlap(body,restored)-volume)<1.e-6
    stl=out/(name+".stl")
    # Place the thin followers flat for printing. STEP stays in fit axes.
    flat=name in ("long_shoe","old_shoe","wide_reject")
    if flat:
        body=body.rotate((0.,0.,0.),(0.,1.,0.),90.)
        body=body.translate(tuple(-bounds(body)[0]))
        target=bounds(body)
    ok=body.exportStl(str(stl),tolerance=.004,angularTolerance=.07,relative=False,parallel=False)
    if not ok:
        raise ValueError(stl.name)
    return dict(step=meta(step),stl=meta(stl),print_axes="ZYX" if flat else "XYZ",
                solid_mm3=round(volume,6),
                **stl_check.validate(stl,volume,target))


def record(out):
    out.mkdir(parents=True,exist_ok=True)
    tracks=list(channels())
    body,lid=strip(tracks)
    measurements=check_tracks(body,lid,tracks)
    bodies=dict(strip=body,cap=lid,**{k:block(v) for k,v in BLOCKS.items()})
    files={k:export(out,k,s) for k,s in bodies.items()}
    paths=[HERE/n for n in ("follower.py","strip_spec.py","stl_check.py","inspect_fit.py")]
    paths.extend(ROOT/n for n in ("robot/follower_fit.py","scripts/follower_trials.py","scenes/follower.json"))
    return dict(cadquery=cq.__version__,inputs={str(p.relative_to(ROOT)):hash_file(p) for p in paths},
                checks=measurements,parts=files,command=".local/cad/bin/python -m hardware.cad.follower")


def geometry(d):
    out=json.loads(json.dumps(d))
    for item in out["parts"].values():
        del item["step"]["bytes"],item["step"]["sha256"]
    return out


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write",action="store_true",help="update the public record on a new revision")
    args=parser.parse_args()
    with Budget().reserve(250_000_000):
        result=record(OUT)
        data=json.dumps(result,indent=2,sort_keys=True)+"\n"
        atomic(OUT/"checks.json",data)
        if args.write:
            atomic(PUBLIC,data)
        assert geometry(result)==geometry(json.loads(PUBLIC.read_text()))
        print("Round-trip checks complete on",len(result["parts"]),"parts")
        print("Validated poses",sum(len(t["poses"]) for t in result["checks"]))


if __name__=="__main__":
    main()
