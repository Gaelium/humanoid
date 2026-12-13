"""F39w. Two unpowered pads for the original housed jaw. SI conversion is downstream."""
import argparse
from functools import lru_cache
import json
import re
from tempfile import TemporaryDirectory
from pathlib import Path
import cadquery as cq
import numpy as np

from robot.ledger import atomic,hash_file
from robot.storage import Budget,ROOT
from . import stl_check,inspect_fit
from .parts import box,shift,mirror,y_bore,z_bore,assembly,Part,B

HERE=Path(__file__).parent
OUT=ROOT/".local/fit/end64"
PUBLIC=HERE/"pad64.json"
METHODS=("solid","wrap")
DENSITY=1.18
BULK=1.25
POSITIONS=((0.,0.,0.),(18.,-.13,0.),(0.,.30,3.5),(54.,-.30,-3.5))
WIDTH=64.


def blank(r,width,rounded=True):
    """Build one stepped extrusion with a separately controlled half-cylinder."""
    a=box((126.,8.-r,-52.),(170.,8.+r,52.))
    a=a.fuse(box((170.,8.-r,-width/2.),(176.,8.+r,width/2.)))
    if rounded:
        front=z_bore(176.,8.,-width/2.,r,width).intersect(box((176.,-1.,-55.),(185.,17.,55.)))
        a=a.fuse(front)
    return a.clean()


@lru_cache(maxsize=4)
def pad(method,width=WIDTH):
    if method not in METHODS or not 20.<=width<=104.:
        raise ValueError("Unknown end profile")
    skin=blank(8.,width)
    if method=="wrap":
        core=blank(7.,width)
        height=1.
    else:
        core=shift(blank(7.,width,False),1.)
        height=2.
    # Remove the unrecessed core first to keep clearances open and both seats accessible.
    slot=box((125.9,4.8,-19.2),(134.2,17.1,19.2))
    skin=skin.cut(core).cut(slot).clean()
    core=core.cut(slot)
    for z in (-11.,11.):
        core=core.cut(y_bore(130.,height-.2,z,1.65,5.-height+.2),
                      cq.Solid.makeCone(3.1,1.65,1.45,(130.,height,z),B))
    core=core.clean()
    assert all(len(x.Solids())==1 and x.isValid() for x in (core,skin))
    return core,skin


def mass_assignment(method):
    core,skin=pad(method)
    silicone=skin.Volume()*.001*DENSITY
    polymer=65.-4.-silicone
    fill=polymer/(core.Volume()*.001*BULK)
    if not 0.<fill<=1.:
        raise ValueError("Core mass cannot be achieved")
    return dict(silicone_g=silicone,polymer_g=polymer,hardware_g=4.,fraction=fill,
                core_density=fill*BULK,core_cc=.001*core.Volume(),skin_cc=.001*skin.Volume())


def placed(method,q,twist,travel):
    items=assembly(q,twist,True,travel)
    mass=mass_assignment(method)
    for j,s in enumerate((1,-1)):
        for name,body,d in zip(("core","skin"),pad(method),(mass["core_density"],DENSITY)):
            p=next(a for a in items if a.name==f"{j}_{name}")
            p.body=shift(mirror(shift(body,q),s),travel)
            p.density=d
    return items


def intrinsic(p):
    solid=p.body.Solids()[0]
    m=p.weight()
    center=np.asarray(solid.Center().toTuple())
    tensor=np.asarray(cq.Shape.matrixOfInertia(solid))*m/solid.Volume()
    return m,center,tensor


def moments(components):
    m=sum(x[0] for x in components)
    center=sum(a*r for a,r,_ in components)/m
    tensor=np.zeros((3,3))
    for a,r,t in components:
        h=r-center
        tensor+=t+a*((h@h)*np.eye(3)-np.outer(h,h))
    eig=np.linalg.eigvalsh(tensor)
    assert eig[0]>0 and eig[-1]<eig[0]+eig[1]
    return dict(g=round(m,7),mm=np.round(center,7).tolist(),g_mm2=np.round(tensor,7).tolist())


def weigh(method,items):
    # Mass equivalent of the two screws. Centers at the midpoint of the available path.
    metric={}
    for j,s in enumerate((1,-1)):
        prefix=f"{j}_"
        jaw=[p for p in items if p.group==prefix]
        front=[p for p in jaw if p.name in (prefix+"core",prefix+"skin")]
        assert len(jaw)==5 and len(front)==2
        offset=.5*((1. if method=="wrap" else 2.)+14.)
        fasteners=[(2.,np.array([130.,s*offset,z]),np.zeros((3,3))) for z in (-11.,11.)]
        for key,data in (("tip",front),("slide",jaw)):
            metric[key+str(j)]=moments([intrinsic(p) for p in data]+fasteners)
    metric["fixed"]=moments([intrinsic(p) for p in items if p.group=="fixed" and p.weight() is not None])
    metric["unknown"]=[p.name for p in items if p.weight() is None]
    return metric


def exported(path):
    return dict(path=str(path.relative_to(ROOT)),bytes=path.stat().st_size,sha256=hash_file(path))


def export(body,name,out):
    target=inspect_fit.bounds(Part(name,body,"finger"))
    model=body.translate(tuple(-target[0]))
    stl=out/(name+".stl")
    if not model.exportStl(str(stl),tolerance=.003,angularTolerance=.06,relative=False,parallel=False):
        raise ValueError(stl.name)
    checks=stl_check.validate(stl,body.Volume(),target-target[0])
    step=out/(name+".step")
    cq.exporters.export(body,str(step))
    # Header date follows the study date, so a rebuild does not depend on local time.
    content,n=re.subn(r"'\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d'","'2026-12-13T00:00:00'",step.read_text())
    assert n==1
    atomic(step,content)
    recovered=cq.importers.importStep(str(step)).val()
    assert recovered.isValid() and len(recovered.Solids())==1
    np.testing.assert_allclose(recovered.Volume(),body.Volume(),rtol=1.e-7)
    np.testing.assert_allclose(recovered.Center().toTuple(),body.Center().toTuple(),atol=1.e-5)
    return dict(stl=exported(stl),step=exported(step),check=checks,base=target[0].tolist())


def evaluate(out):
    out.mkdir(parents=True,exist_ok=True)
    from .parts import finger
    for x,y in zip(pad("solid",44.),finger(True),strict=True):
        np.testing.assert_allclose(x.Volume(),y.Volume(),rtol=1.e-9)
        np.testing.assert_allclose(inspect_fit.overlap(x,y),x.Volume(),rtol=1.e-9)
    data={}
    for method in METHODS:
        rows=[]
        for q,twist,travel in POSITIONS:
            print("Fit",method,q,twist,travel,flush=True)
            items=placed(method,q,twist,travel)
            if not rows:
                props=weigh(method,items)
            d=inspect_fit.check(items)
            parts=d.pop("parts")
            changed={k:v for k,v in parts.items() if k.endswith(("_skin","_core"))}
            assert len(changed)==4 and d["pairs"]==820
            rows.append(dict(d,half_gap_mm=q,twist_rad=twist,float_mm=travel,parts=changed))
        files={part:export(body,method+"_"+part,out)
               for part,body in zip(("core","skin"),pad(method),strict=True)}
        data[method]=dict(target=mass_assignment(method),bodies=props,poses=rows,files=files)
    inputs=[Path(__file__),HERE/"parts.py",HERE/"stl_check.py",HERE/"inspect_fit.py",HERE/"fit.json"]
    return dict(sha256={str(p.relative_to(ROOT)):hash_file(p) for p in inputs},cadquery=cq.__version__,
                threshold_mm3=inspect_fit.EPS,width_mm=WIDTH,concepts=data,
                passed=not any(p["overlap_mm3"] for a in data.values() for p in a["poses"]))


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--publish",action="store_true")
    args=cli.parse_args()
    with Budget().reserve(180_000_000):
        if PUBLIC.exists() and (OUT/"measure.json").exists():
            with TemporaryDirectory(dir=OUT.parent) as location:
                rebuilt=evaluate(Path(location))
                value=json.dumps(rebuilt,sort_keys=True,indent=2,allow_nan=False)+"\n"
                value=value.replace(str(Path(location).relative_to(ROOT))+"/",str(OUT.relative_to(ROOT))+"/")
                if value!=PUBLIC.read_text():
                    atomic(OUT/"recheck.json",value)
                    raise SystemExit("Rebuild differs. Compare recheck.json with the published record.")
                print("Repeat matches the complete CAD record")
            raise SystemExit(0)
        data=evaluate(OUT)
        content=json.dumps(data,indent=2,sort_keys=True,allow_nan=False)+"\n"
        atomic(OUT/"measure.json",content)
        print("passed",data["passed"])
        if not data["passed"]:
            raise SystemExit("Interference, see the local report")
        if args.publish:
            if PUBLIC.exists() and PUBLIC.read_text()!=content:
                raise SystemExit("Keep the previous record. Compare the local report.")
            atomic(PUBLIC,content)
