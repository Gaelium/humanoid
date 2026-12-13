"""F41b.2. Retain the first board as a rejection control. Only the inner margin changes."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import cadquery as cq

from robot.ledger import ROOT,hash_file,atomic
from robot.storage import Budget
from . import optical_fit as old,inspect_fit
from .parts import box

HERE=Path(__file__).parent
OUT=ROOT/".local/fit/boards"
PUBLIC=HERE/"boards.json"


def placed(q,t,s,z):
    items=old.placed(q,t,s,z)
    for j,sign in enumerate((1,-1)):
        pcb=next(p for p in items if p.name==f"output_pcb_{j}")
        outer=old.AXIS+sign*old.R+s
        a,b=sorted((outer-sign*2.5,outer+sign*12.))
        pcb.body=box((97.05,a,-7.4),(98.05,b,7.4))
    return items


def measure(folder):
    tests=[]
    for q,t,s,z in old.early_layout.POSES:
        items=placed(q,t,s,z)
        a=inspect_fit.check(items)
        data=a.pop("parts")
        if not tests:
            neutral=items
            mass=old.pad64.weigh("wrap",items)
            bounds={k:v for k,v in data.items() if k.startswith(("output_","input_","drive_plate"))}
            control=old.negative(items)
        print(q,t,s,a["pairs"],a["overlap_mm3"],flush=True)
        tests.append(dict(half_gap_mm=q,twist_rad=t,float_mm=s,axial=z,**a))
    passed=not any(m["overlap_mm3"] for m in tests)
    files={}
    prior=json.loads(old.PUBLIC.read_text())
    if passed:
        files["assembly"]=old.export(neutral,folder)
        files["plate"]=prior["files"]["plate"]
    sources={**prior["sha256"],**{str(p.relative_to(ROOT)):hash_file(p) for p in (old.PUBLIC,Path(__file__))}}
    return dict(passed=passed,threshold_mm3=inspect_fit.EPS,cadquery=cq.__version__,negative=control,
                poses=tests,dimensions=bounds,bodies=mass,prior_fixed_g=prior["prior_fixed_g"],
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
                if not dest.exists():
                    p.rename(dest)
            atomic(OUT/"measure.json",value)
            if args.publish and not PUBLIC.exists():
                atomic(PUBLIC,value)
            print("Verified",len(data["poses"]),"assemblies. Fixed grams",data["bodies"]["fixed"]["g"])


if __name__=="__main__":
    main()
