"""F38c. Fixed path, constant clock changes, no change to the parking bias."""
from scripts.challenges import store
from scripts.wrist_inertia import MATCH
from scripts.wrist_trials import cases

FACTORS=(1.2,1.4)


def apply(c,factor):
    assert c["tempo"]==(2. if c["tool"]=="stick" else 2.5)
    return dict(c,tempo=round(c["tempo"]*factor,5),
                wrist_plant=dict(model=c["series"]["plant"],losses=True,gears="three"))


def trials():
    for factor in FACTORS:
        for c in cases(MATCH):
            yield apply(c,factor)


def choose(rows):
    rows=sorted(rows,key=lambda r:r["case"])
    assert [r["initial"] for r in rows]==list(trials())
    for j,factor in enumerate(FACTORS):
        if all(r["outcome"]=="pass" for r in rows[12*j:12*(j+1)]):
            return factor
    raise ValueError("No common timing across tasks")


def challenge(factor):
    for c in cases([i+j for i in MATCH for j in (4,8)]):
        assert c["mode"] in ("E","A")
        yield apply(c,factor)


if __name__=="__main__":
    import sys
    if sys.argv[1:]==["slower"]:
        store("wristslow",dict(common={},cases=list(challenge(1.4))))
    elif sys.argv[1:]==["select"]:
        from scripts.cloth_report import groups
        factor=choose(groups("wristtime")["wristtime"])
        print(factor)
        store("wristother",dict(common={},cases=list(challenge(factor))))
    else:
        store("wristtime",dict(common={},cases=list(trials())))
