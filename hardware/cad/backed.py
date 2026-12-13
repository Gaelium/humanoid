"""F40k. Complete unpowered hand with the inner buildup on both tabs."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from robot.ledger import ROOT,hash_file,atomic
from robot.storage import Budget
from . import parts,relief,relief_check,stiffen,early_layout,inspect_fit,pad64,optical_fit

OUT=ROOT/".local/fit/backed"
PUBLIC=Path(__file__).with_suffix(".json")


def fingerprint():
    d=relief_check.check(local=True)
    s=json.loads(stiffen.PUBLIC.read_text())
    for k,v in s["sha256"].items():
        assert hash_file(ROOT/k)==v
    a=s["cases"]["tab"]["step"]
    assert hash_file(ROOT/a["path"])==a["sha256"]
    return {**d["sha256"],**s["sha256"],**{str(p.relative_to(ROOT)):hash_file(p) for p in
                 (Path(__file__),stiffen.PUBLIC,Path(relief_check.__file__))}}


def transform(body,q,side,shift):
    return parts.shift(parts.mirror(parts.shift(body,q),side),shift)


def check(q,t,s,z):
    items=relief.placed(q,t,s,z)
    by_name={item.name:item for item in items}
    assert len(items)==len(by_name)==65
    gaps=[]
    for j,side in enumerate((1,-1)):
        tag=f"{j}_"
        stem=by_name[tag+"stem"]
        stem.body=transform(stiffen.shape("tab"),q,side,s)
        build=transform(stiffen.build_up(),q,side,s)
        gaps.append({key:round(build.distance(by_name[tag+key].body),7) for key in ("block","rail","rack")})
    profile=inspect_fit.check(items)
    del profile["parts"]
    return items,dict(half_gap_mm=q,twist_rad=t,float_mm=s,axial=z,**profile,
                    nominal=[relief.clearance(items,j,0.) for j in (0,1)],
                    inward=[relief.clearance(items,j,.20) for j in (0,1)],added_mm=gaps)


def freeze(path,data):
    text=json.dumps(data,sort_keys=True,indent=2,allow_nan=False)+"\n"
    if path.exists():
        if text!=path.read_text():
            atomic(OUT/(path.stem+".review.json"),text)
            raise FileExistsError(path.name)
    else:
        atomic(path,text)


def evaluate(refresh):
    signatures=fingerprint()
    cases=[]
    for i,p in enumerate(early_layout.POSES):
        file=OUT/f"pose-{i}.json"
        if refresh or not file.exists() or (i==0 and not (OUT/"backed.step").exists()):
            items,trial=check(*p)
            snapshot=dict(sources=signatures,record=trial)
            if not i:
                snapshot["bodies"]=pad64.weigh("wrap",items)
                with TemporaryDirectory(dir=OUT.parent) as tmp:
                    detail=optical_fit.export(items,Path(tmp))
                    src=Path(tmp)/"opposed.step"
                    dst=OUT/"backed.step"
                    if dst.exists():
                        assert hash_file(dst)==detail["sha256"]
                    else:
                        src.rename(dst)
                    snapshot["assembly"]=pad64.exported(dst)
            freeze(file,snapshot)
        a=json.loads(file.read_text())
        assert a["sources"]==signatures
        if not i:
            assembly=a["assembly"]
            bodies=a["bodies"]
        cases.append(a["record"])
        q=cases[-1]
        print(i,len(q["overlap_mm3"]),*[g["mm"] for g in q["inward"]],q["added_mm"][0],flush=True)
    good=all(not q["overlap_mm3"] and q["pairs"]==2080 and
             min(a["mm"] for a in q["nominal"])>=.35-1.e-6 and
             min(a["mm"] for a in q["inward"])>=.15-1.e-6 and
             min(min(d.values()) for d in q["added_mm"])>=.30-1.e-6 for q in cases)
    ref=json.loads(relief.PUBLIC.read_text())
    initial=json.loads(stiffen.PUBLIC.read_text())["cases"]["tab"]
    for key in ("fixed","tip0","tip1","unknown"):
        assert ref["bodies"][key]==bodies[key]
    for i in range(2):
        name=f"slide{i}"
        np.testing.assert_allclose(bodies[name]["g"]-ref["bodies"][name]["g"],
                                   initial["delta_taper_g"],rtol=0.,atol=1.e-6)
    assert hash_file(ROOT/assembly["path"])==assembly["sha256"]
    return dict(poses=cases,bodies=bodies,sha256=signatures,assembly=assembly,
                passed=good,version=parts.cq.__version__)


if __name__=="__main__":
    c=argparse.ArgumentParser()
    c.add_argument("--repeat",action="store_true")
    with Budget().reserve(320_000_000):
        OUT.mkdir(parents=True,exist_ok=True)
        data=evaluate(c.parse_args().repeat)
        freeze(OUT/"fit.json",data)
        freeze(PUBLIC,data)
        print("Complete",data["passed"],hash_file(PUBLIC))
