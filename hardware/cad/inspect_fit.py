"""F39f. Solid common-volume checks. Run from repository root inside CAD env."""
import argparse
from itertools import combinations
from pathlib import Path
import json
from time import monotonic

import numpy as np
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from .parts import assembly,cq
from robot.storage import Budget,ROOT
from robot.ledger import atomic,hash_file

SCENES=((18.,-.13,True,0.), (0.,.30,False,3.5), (54.,-.30,False,-3.5))
EPS=.001
HERE=Path(__file__).parent


def overlap(a,b):
    # Keep the CPU workers available for parallel physical simulations.
    op=BRepAlgoAPI_Common()
    from OCP.TopTools import TopTools_ListOfShape
    arg,tools=TopTools_ListOfShape(),TopTools_ListOfShape()
    arg.Append(a.wrapped)
    tools.Append(b.wrapped)
    op.SetArguments(arg)
    op.SetTools(tools)
    op.SetRunParallel(False)
    op.Build()
    if not op.IsDone():
        raise ValueError("Solid intersection failed")
    return sum(abs(s.Volume()) for s in cq.Shape.cast(op.Shape()).Solids())


def bounds(p):
    b=p.body.BoundingBox()
    return np.array([[b.xmin,b.ymin,b.zmin],[b.xmax,b.ymax,b.zmax]])


def check(items,verbose=False):
    start=monotonic()
    boxes={}
    material={}
    for p in items:
        assert p.name not in boxes
        boxes[p.name]=bounds(p)
        v=p.body.Volume()
        assert len(p.body.Solids())==1 and v>.01 and p.body.isValid(),p.name
        material[p.name]={"volume_mm3":round(v,4),"mass_g":None if p.weight() is None else round(p.weight(),5),
                         "kind":p.kind,"bounds_mm":np.round(boxes[p.name],5).tolist(),"group":p.group}
    total=count=0
    findings=[]
    for a,b in combinations(items,2):
        total+=1
        x,y=boxes[a.name],boxes[b.name]
        if np.any(np.minimum(x[1],y[1])<=np.maximum(x[0],y[0])):
            continue
        count+=1
        v=overlap(a.body,b.body)
        if v>EPS:
            findings.append((a.name,b.name,round(v,6)))
            print("REJECT",*findings[-1],flush=True)
        if verbose:
            print(f"{monotonic()-start:.2f} s {a.name} / {b.name}  {v:.7f}",flush=True)
    return dict(parts=material,pairs=total,intersection_calls=count,overlap_mm3=findings)


def evaluate(poses,verbose=False,recess=True):
    tests=[]
    for q,twist,step,travel in poses:
        print("Fit pose",q,twist,step,travel,flush=True)
        d=check(assembly(q,twist,step,travel,recess),verbose)
        d.update(half_gap_mm=q,twist_rad=twist,step=step,float_mm=travel)
        print(len(d["parts"]),"solids,",d["pairs"],"pairs,",d["intersection_calls"],"common calls,",
              len(d["overlap_mm3"]),"collisions",flush=True)
        tests.append(d)
    files=[HERE/f for f in ("requirements.lock","parts.py","rack_check.py","inspect_fit.py")]
    files.extend(ROOT/"robot"/f for f in ("jaw_guide.py","hub_cell.py","tooth.py"))
    return dict(sha256={str(x.relative_to(ROOT)):hash_file(x) for x in files},poses=tests,cadquery=cq.__version__,
                threshold_mm3=EPS,recess=recess,passed=not any(d["overlap_mm3"] for d in tests))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--show",action="store_true")
    p.add_argument("--original",action="store_true")
    p.add_argument("--label",default="inspect")
    p.add_argument("--scene",type=int,choices=range(len(SCENES)))
    a=p.parse_args()
    assert a.label.isidentifier()
    with Budget().reserve(5_000_000):
        path=ROOT/".local"/"fit"/(a.label+".json")
        path.parent.mkdir(parents=True,exist_ok=True)
        result=evaluate(SCENES if a.scene is None else [SCENES[a.scene]],a.show,not a.original)
        atomic(path,json.dumps(result,indent=2,sort_keys=True)+"\n")
        if not result["passed"]:
            raise SystemExit("Rejected geometry, see "+str(path.relative_to(ROOT)))
