"""Select material controls from the explicitly allowed calibration interval."""
from itertools import product

from scripts.challenges import store
from robot.ledger import records
from robot.run import exact_case

NUMERIC={"corner","strain","overflow","solver","clock","nonfinite","support_penetration"}
HOLDOUT=("shake_fast","twist_fast","twist_slow")


def valid(row):
    return not NUMERIC.intersection(row["events"])


def candidates():
    rows=[r for r in records(batch="hangertune") if r["outcome"] in ("fail","pass")]
    assert len(rows)==24
    order=sorted([r for r in rows if valid(r)],key=lambda r:(r["metrics"]["rmse_mm"],r["case"]))
    assert len(order)>=2
    return order[:2]


def settings(row,size,sub,iterations):
    return dict(exact_case(row), mesh=[size*2+1,size*3+1],dt=1/(sub*120),substeps=sub,
                iterations=iterations,calibration=row["id"])


def refinement():
    grid=[*product([8,16],[4,8],[8,16]),(32,8,16),(16,16,16)]
    return [settings(row,*level) for row in candidates() for level in grid]


def validation():
    selected=[r for r in records(batch="hangergrid") if r["initial"]["mesh"]==[33,49] and
              r["initial"]["iterations"]==16 and r["initial"]["substeps"]==8 and r["outcome"] in ("pass","fail")]
    assert len(selected)==2
    return [dict(exact_case(r),frames=None,trial=f"cotton_A3_{motion}_hanger") for r in selected if valid(r)
            for motion in HOLDOUT]


if __name__=="__main__":
    import sys
    which=sys.argv[1]
    cases={"hangergrid":refinement,"hangercheck":validation}[which]()
    if not cases:
        raise SystemExit("No stable controls")
    store(which,dict(runtime="accelerated",common={},cases=cases))
