"""G5a. A common mount and a dry manual comparator. All dimensions in mm."""
import json
from pathlib import Path
from functools import lru_cache
from tempfile import TemporaryDirectory

import cadquery as cq
import numpy as np

from . import pad64,inspect_fit
from .parts import box,B,y_bore,z_bore,mirror,shift
from robot.ledger import atomic,hash_file
from robot.storage import Budget,ROOT

HERE=Path(__file__).parent
OUT=ROOT/".local/fit/surface"
PUBLIC=HERE/"surface.json"


def contour(r,t=0.,start=126.):
    """Solid outside or solid insert, with a 1 mm nominal coating when t=1."""
    if r not in (2,8) or t not in (0.,1.):
        raise ValueError("Unregistered distal end")
    end=184.-r
    join=170.-t if r==2 else 170.
    base=box((start,t,-52.),(join,16.-t,52.))
    neck=box((join,t,-32.),(end,2*r-t,32.))
    cap=z_bore(end,r,-32.,r-t,64.).intersect(box((end,-1.,-33.),(185.,17.,33.)))
    return base.fuse(neck,cap).clean()


@lru_cache(maxsize=2)
def installed(r):
    outer,core=contour(r),contour(r,1.)
    slot=box((125.9,4.8,-19.2),(134.2,17.1,19.2))
    skin=outer.cut(core).cut(slot).clean()
    core=core.cut(slot)
    for z in (-11.,11.):
        core=core.cut(y_bore(130.,.8,z,1.65,4.),
                      cq.Solid.makeCone(3.1,1.65,1.45,(130.,1.,z),B))
    core=core.clean()
    for item in (core,skin):
        assert item.isValid() and len(item.Solids())==1
    assert inspect_fit.overlap(core,skin)<1.e-6
    return core,skin


def manual(r):
    """Integral handle behind the same core, with guide holes and no exposed fasteners."""
    part=contour(r,1.,100.)
    for s in (-1.,1.):
        part=part.cut(y_bore(112.,0.,35.*s,3.25,16.))
    # The flat transverse back prints on the bed. Shaft centers are at Z=12.
    return part.clean().translate((-100.,0.,0.)).rotate((0.,0.,0.),(0.,1.,0.),-90.)


def sliding_pair(r,gap):
    """Dry fit of two manual pieces on two plain rods. No captive mechanism."""
    section=manual(r)
    pieces=[mirror(shift(section,gap/2.),s) for s in (1,-1)]
    rods=[y_bore(x,-90.,12.,3.,180.) for x in (-35.,35.)]
    assert inspect_fit.overlap(*pieces)<1.e-7
    for p in pieces:
        for b in rods:
            assert inspect_fit.overlap(p,b)<1.e-7
    return min(p.distance(b) for p in pieces for b in rods)


def geometry(r,q,twist,float_mm):
    items=pad64.placed("wrap",q,twist,float_mm)
    for j,s in enumerate((1,-1)):
        for name,body in zip(("core","skin"),installed(r),strict=True):
            p=next(a for a in items if a.name==f"{j}_{name}")
            p.body=shift(mirror(shift(body,q),s),float_mm)
    return items


def generate(out):
    out.mkdir(parents=True,exist_ok=True)
    for p,q in zip(installed(8),pad64.pad("wrap"),strict=True):
        np.testing.assert_allclose(inspect_fit.overlap(p,q),p.Volume(),rtol=1e-8)
        np.testing.assert_allclose(p.Volume(),q.Volume(),rtol=1e-8)
    data={}
    for r in (8,2):
        manual_body=manual(r)
        files={"manual":pad64.export(manual_body,f"manual_R{r}",out)}
        clear=[sliding_pair(r,g) for g in (0.,36.,104.)]
        np.testing.assert_allclose(clear,.25,atol=1.e-6)
        for key,body in zip(("core","skin"),installed(r),strict=True):
            files[key]=pad64.export(body,f"mounted_R{r}_"+key,out)
        poses=[]
        for q,twist,travel in pad64.POSITIONS:
            print("Installed",r,q,twist,travel,flush=True)
            items=geometry(r,q,twist,travel)
            if not poses:
                props=pad64.weigh("wrap",items)
            d=inspect_fit.check(items)
            d.pop("parts")
            assert d["pairs"]==820 and not d["overlap_mm3"]
            poses.append(dict(d,half_gap_mm=q,twist_rad=twist,float_mm=travel))
        data[str(r)]=dict(files=files,poses=poses,bodies=props,manual_cc=round(manual_body.Volume()*.001,6),
                          guide_mm=np.round(clear,5).tolist())
    paths=[Path(__file__),HERE/"pad64.py",HERE/"parts.py",HERE/"inspect_fit.py",HERE/"stl_check.py"]
    return dict(cadquery=cq.__version__,sha256={str(p.relative_to(ROOT)):hash_file(p) for p in paths},
                variants=data)


if __name__=="__main__":
    with Budget().reserve(160_000_000):
        OUT.mkdir(parents=True,exist_ok=True)
        if PUBLIC.exists():
            with TemporaryDirectory(dir=OUT.parent) as folder:
                test=Path(folder)
                candidate=json.dumps(generate(test),sort_keys=True,indent=2).replace(str(test.relative_to(ROOT)),
                                                                                     str(OUT.relative_to(ROOT)))
                assert json.loads(candidate)==json.loads(PUBLIC.read_text())
                for p in test.iterdir():
                    if not (OUT/p.name).exists():
                        (OUT/p.name).write_bytes(p.read_bytes())
                    assert hash_file(p)==hash_file(OUT/p.name)
        else:
            data=generate(OUT)
            atomic(PUBLIC,json.dumps(data,sort_keys=True,indent=2)+"\n")
