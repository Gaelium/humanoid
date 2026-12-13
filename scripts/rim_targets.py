"""F37i. Change hand length and rim target independently in the second unload."""
import json
from scripts.challenges import store,SCENES

LEVELS=(("packed159",.024),("packed155",.028),("packed159",.028))


def trials():
    base=json.loads((SCENES/"reachrack.json").read_text())
    lookup={c["matched_case"]:c for c in base["cases"]}
    for i in (153,155,149,151,152,154,148,150,144,145,146,147):
        c=lookup[i]
        assert c["design"]=="packed155" and c["task"]=="unload" and c["seed"]==24001
        assert c["guide_sweep"] and c["lip"]==.024
        for hand,height in LEVELS:
            yield dict(c,design=hand,lip=height)


if __name__=="__main__":
    store("rimtarget",dict(common={},cases=list(trials())))
