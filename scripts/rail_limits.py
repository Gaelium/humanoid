"""F37d. Fixed poses at the rim and live, single-contact CPU controls."""
from robot.ledger import records
from robot.run import exact_case
from scripts.challenges import store
from scripts.wet_motion import matrix


def poses():
    cases=[]
    traces={r["case"]:r for r in records(batch="wetlib") if r["outcome"] in {"pass","fail"}}
    for i in (0,6):
        r=traces[i]
        for mode in ("tight","single_tight"):
            cases.append(dict(scene=exact_case(r),event=r["metrics"]["directions"]["brush"]["worst"],
                              source=r["id"],algorithm=mode,require_exact=mode=="tight"))
    return dict(common=dict(model="brush_contact",task="rail",design="packed"),
                runtime="accelerated",cases=cases)


def motions():
    return dict(common={},runtime="accelerated",cpu_rigid=True,
                cases=[dict(c,narrowphase="single_tight") for c in matrix(False)["cases"]])


if __name__=="__main__":
    store("railrim",poses())
    store("wetsingle",motions())
