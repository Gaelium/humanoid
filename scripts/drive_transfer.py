"""F38e. Preserve every F37g/F37i setup, replace only the wrists and floor tempo."""
import json
from scripts.challenges import SCENES,store
from scripts.wrist_voltage import apply,choose
from scripts.wrist_timing import apply as pace
from scripts.wrist_trials import PICKS,BEVEL

REUSE=set(PICKS+BEVEL)
BATCHES=("drivetools","driverack","drivesink")


def bases():
    original={}
    for name in ("reachtools","reachsink","rimcheck","rimtarget"):
        scene=json.loads((SCENES/(name+".json")).read_text())
        assert not scene["common"]
        for c in scene["cases"]:
            if name=="rimtarget" and (c["design"]!="packed155" or c["lip"]!=.028):
                continue
            i=c["matched_case"]
            assert i not in original
            assert c["dt"]==.00025 and c["design"]=="packed155"
            original[i]=c
    assert sorted(original)==list(range(240))
    return original


def command(c):
    base=dict(c,wrist_case=c["matched_case"],wrist_audit=True)
    if c["task"]=="floor":
        base=pace(base,1.4)
    else:
        base["wrist_plant"]=dict(gears="three",model=c["series"]["plant"],losses=True)
    return apply(base,3)


def trials():
    prior=bases()
    cases=[command(c) for i,c in sorted(prior.items()) if i not in REUSE]
    # Interleave the task changes with the first set of floor runs.
    tools=sorted((c for c in cases if c["model"] in ("counter","stand")),
                 key=lambda c:(c["mode"]!="M",c["model"]!="counter",c["matched_case"]))
    rack=[c for c in cases if c["model"]=="cycle"]
    sink=[c for c in cases if c["model"]=="sink"]
    assert (len(tools),len(rack),len(sink))==(132,48,24)
    return tools,rack,sink


def check_reuse(g):
    assert choose(g)==3
    earlier=g["wristpwm"][36:]+g["pwmsense"][:24]
    base=bases()
    assert {r["initial"]["wrist_case"] for r in earlier}==REUSE
    for r in earlier:
        assert command(base[r["initial"]["wrist_case"]])==r["initial"]
    return earlier


if __name__=="__main__":
    from scripts.cloth_report import groups
    check_reuse(groups("wristpwm wristtime pwmsense"))
    for name,rows in zip(BATCHES,trials(),strict=True):
        options=dict(runtime="accelerated",cpu_rigid=True) if name=="drivesink" else {}
        store(name,dict(common={},cases=rows,**options))
