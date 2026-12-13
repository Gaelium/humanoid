"""Develop on two sets of wash motions and freeze the selected hardware before refinement."""
import json
from scripts.challenges import store,SCENES

STARTS=tuple(range(156,160))+tuple(range(172,176))
HARDWARE=(("staged",0.),("damped",0.),("staged",80000.),("damped",80000.))


def controls():
    base=json.loads((SCENES/"reachsink.json").read_text())
    assert base["common"]=={}
    for arm in base["cases"]:
        if arm["matched_case"] not in STARTS:
            continue
        for spring,face in HARDWARE:
            c=dict(arm,withdrawal=True)
            if face or spring!="staged":
                c["series"]=dict(arm["series"],spring=spring)
                if face:
                    c["series"].update(face=face)
            yield c


if __name__=="__main__":
    store("letgo",dict(common={},cases=list(controls()),runtime="accelerated",cpu_rigid=True))
