"""F45b. Preserve the gripping face and actually mate the rear of the core."""
from functools import lru_cache
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from robot.ledger import ROOT,hash_file,atomic
from robot.storage import Budget
from hardware.fea import seat_balance as eq
from . import parts as p,stiffen,backed,backed_check,relief,pad64,early_layout,inspect_fit,optical_fit

OUT=ROOT/".local/fit/seated"
PUBLIC=Path(__file__).with_suffix(".json")
KINDS=("short","long")
KEYS=("stem","core","skin")


def sources():
    prior=backed_check.check(local=True)
    return {**prior["sha256"],**{str(q.relative_to(ROOT)):hash_file(q) for q in
            (Path(__file__),Path(eq.__file__),Path(backed_check.__file__),backed.PUBLIC)}}


def valid(x):
    assert len(x.Solids())==1 and x.Volume()>0 and x.isValid()
    return x


@lru_cache(maxsize=2)
def stem(key):
    part=stiffen.shape("tab")
    if key=="short":
        return part
    if key!="long":
        raise ValueError("Unknown support")
    extra=p.box((134.,5.,-19.),(164.,12.5,19.))
    for y,z in p.FASTEN:
        if y>0:
            extra=extra.cut(p.cylinder(133.9,164.5,eq.BORE,y,z))
    for z in (-11.,11.):
        extra=extra.cut(p.y_bore(158.,4.9,z,1.25,6.85))
    return valid(part.fuse(extra).clean())


@lru_cache(maxsize=2)
def shape(key):
    length=eq.LENGTHS[key]
    pocket=p.box((125.9,5.,-19.2),(length+.20,17.1,19.2))
    blank=pad64.blank(7.,pad64.WIDTH)
    core=blank.cut(pocket)
    skin=pad64.blank(8.,pad64.WIDTH).cut(blank).cut(pocket).clean()
    for x in eq.LOCS[key]:
        for z in (-11.,11.):
            core=core.cut(p.y_bore(x,.8,z,1.65,4.3),
                         p.cq.Solid.makeCone(3.1,1.65,1.45,(x,1.,z),p.B))
    return {"stem":stem(key),"core":valid(core.clean()),"skin":valid(skin)}


def faces(body,y):
    plane=[f for f in body.Faces() if f.geomType()=="PLANE" and
           abs(f.Center().y-y)<1.e-7 and abs(f.normalAt().y)>.999999]
    if not plane:
        raise ValueError("Missing normal bearing face")
    return plane


def section(key):
    pieces=shape(key)
    body=pieces["stem"]
    shoe=pieces["core"]
    total=sum(a.intersect(b).Area() for a in faces(body,5.) for b in faces(shoe,5.))
    offsets=[]
    for dx,dy,dz in ((0.,0.,0.),(.1999,0.,0.),(0.,0.,.1999),(0.,0.,-.1999),
                     (.21,0.,0.),(0.,0.,.21),(0.,0.,-.21),(0.,-.01,0.)):
        t=body.translate((dx,dy,dz))
        offsets.append([dx,dy,dz,round(inspect_fit.overlap(t,shoe),7)])
    bores={}
    for y,z in p.FASTEN:
        tool=p.cylinder(121.4,165.,3.04,y,z)
        bores[f"block{y:.0f}_{z:.0f}"]=inspect_fit.overlap(tool,body)
    for x in eq.LOCS[key]:
        for z in (-11.,11.):
            pin=p.y_bore(x,.5,z,1.24,10.5)
            tool=p.y_bore(x,.8,z,1.64,4.15)
            cone=p.cq.Solid.makeCone(3.09,1.64,1.45,(x,1.,z),p.B)
            bores[f"seat{x:.0f}_{z:.0f}"]=sum((inspect_fit.overlap(pin,body),inspect_fit.overlap(tool,shoe),
                                               inspect_fit.overlap(cone,shoe)))
    assert max(bores.values())<.001
    assert total>0 and body.distance(shoe)<1.e-7
    assert max(q[-1] for q in offsets[:4])<.001 and min(q[-1] for q in offsets[4:])>.001
    original=pad64.pad("wrap")[1]
    skin=pieces["skin"]
    # The inside gripping surface is the original skin up to Y = 1. The wider section
    # outside the pocket and narrow semicircle must also be unchanged.
    clip=p.box((125.,-.1,-53.),(185.,1.,53.))
    tip=p.box((165.,-1.,-53.),(185.,17.,53.))
    delta=[]
    for shape_clamp in (clip,tip):
        a,b=(s.intersect(shape_clamp) for s in (original,skin))
        delta.append(a.Volume()+b.Volume()-2.*inspect_fit.overlap(a,b))
    assert max(abs(v) for v in delta)<.001
    return dict(seat_mm2=round(total,6),gap_mm=round(body.distance(shoe),7),offsets=offsets,
                access={k:round(v,7) for k,v in bores.items()},common_volume_error_mm3=np.round(delta,8).tolist())


def control():
    old=pad64.pad("wrap")[0]
    bad=inspect_fit.overlap(stem("long"),shape("short")["core"])
    gap=stem("short").distance(old)
    np.testing.assert_allclose(gap,.20,atol=1.e-7)
    assert bad>1.
    return dict(old_gap_mm=round(gap,7),mismatch_mm3=round(bad,6))


def place(key,q,t,s,z):
    items=relief.placed(q,t,s,z)
    table={part.name:part for part in items}
    pieces=shape(key)
    distances=[]
    for j,side in enumerate((1,-1)):
        for k in KEYS:
            a=table[f"{j}_{k}"]
            a.body=backed.transform(pieces[k],q,side,s)
        build=backed.transform(stiffen.build_up(),q,side,s)
        distances.append({k:round(build.distance(table[f"{j}_{k}"].body),7)
                          for k in ("block","rail","rack")})
    report=inspect_fit.check(items)
    del report["parts"]
    return items,dict(half_gap_mm=q,twist_rad=t,float_mm=s,axial=z,**report,added_mm=distances,
                      nominal=[relief.clearance(items,j,0.) for j in (0,1)],
                      inward=[relief.clearance(items,j,.20) for j in (0,1)])


def masses(key,items):
    metrics=pad64.weigh("wrap",items)
    if key=="short":
        return metrics
    for j,sign in enumerate((1,-1)):
        jaw=[p for p in items if p.group==f"{j}_"]
        assert len(jaw)==5
        screws=[(2.,np.array([x,sign*y,z]),np.zeros((3,3))) for x,y in
                ((130.,7.5),(158.,6.)) for z in (-11.,11.)]
        for group in ("slide","tip"):
            subset=[p for p in jaw if group=="slide" or p.name in (f"{j}_core",f"{j}_skin")]
            metrics[group+str(j)]=pad64.moments([pad64.intrinsic(p) for p in subset]+screws)
    return metrics

def freeze(target,data):
    text=json.dumps(data,sort_keys=True,indent=2,allow_nan=False)+"\n"
    if target.exists() and target.read_text()!=text:
        atomic(OUT/(target.stem+".review.json"),text)
        raise FileExistsError(target.name)
    if not target.exists():
        atomic(target,text)


def exports(key,items):
    with TemporaryDirectory(dir=OUT.parent) as tmp:
        folder=Path(tmp)
        meta={k:pad64.export(body,key+"_"+k,folder) for k,body in shape(key).items()}
        ref=optical_fit.export(items,folder)
        path=folder/(key+".step")
        (folder/"opposed.step").rename(path)
        assert hash_file(path)==ref["sha256"]
        meta["assembly"]=pad64.exported(path)
        for src in folder.iterdir():
            dst=OUT/src.name
            if dst.exists():
                assert hash_file(dst)==hash_file(src)
            else:
                src.rename(dst)
        return json.loads(json.dumps(meta).replace(str(folder.relative_to(ROOT))+"/",
                                                   str(OUT.relative_to(ROOT))+"/"))


def evaluate():
    code=sources()
    old=backed_check.check()["bodies"]
    records={key:dict(poses=[]) for key in KINDS}
    comparison=control()
    for i,pose in enumerate(early_layout.POSES):
        for key in KINDS:
            cache=OUT/f"{key}-{i}.json"
            if not cache.exists():
                items,test=place(key,*pose)
                assert len(items)==65
                record=dict(code=code,test=test)
                if not i:
                    record.update(bodies=masses(key,items),seat=section(key),files=exports(key,items))
                freeze(cache,record)
            data=json.loads(cache.read_text())
            assert data["code"]==code
            rec=records[key]
            if not i:
                rec.update({k:data[k] for k in ("bodies","seat","files")})
                rec["added_g"]=[round(rec["bodies"][x]["g"]-old[x]["g"],7) for x in ("slide0","slide1")]
                for x in ("fixed","unknown"):
                    assert rec["bodies"][x]==old[x]
            test=data["test"]
            rec["poses"].append(test)
            print(key,i,len(test["overlap_mm3"]),rec["added_g"],flush=True)
    for rec in records.values():
        rec["passed"]=all(
            p["pairs"]==2080 and not p["overlap_mm3"] and
            min(t["mm"] for t in p["nominal"])>=.35 and
            min(t["mm"] for t in p["inward"])>=.15 and
            min(min(d.values()) for d in p["added_mm"])>=.3 for p in rec["poses"]
        ) and max(rec["added_g"])<=10.
    return dict(code=code,controls=comparison,designs=records,version=p.cq.__version__)


if __name__=="__main__":
    with Budget().reserve(480_000_000):
        OUT.mkdir(parents=True,exist_ok=True)
        report=evaluate()
        freeze(OUT/"fit.json",report)
        freeze(PUBLIC,report)
        print("Finished",hash_file(PUBLIC))
