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


BASE=("packed155",.024)
INPUTS="reachrack stempilot rimtarget"


def original(g):
    prior=g["reachrack"]+[r for r in g["stempilot"] if r["design"]==BASE[0]]
    return {r["initial"]["matched_case"]:r for r in prior}


def choose(g):
    """A single hand and reference across both motors, both faces, all modes."""
    src=original(g)
    assert sorted(src)==list(range(108,156))
    scores={}
    for design,lip in (BASE,*LEVELS):
        subset=[r for r in g["rimtarget"]+list(src.values()) if r["seed"]==24001 and
                (r["design"],r["initial"]["lip"])==(design,lip)]
        assert sorted(r["initial"]["matched_case"] for r in subset)==list(range(144,156))
        for r in subset:
            c=r["initial"]
            assert c==dict(src[c["matched_case"]]["initial"],design=design,lip=lip)
        if all(r["outcome"]=="pass" and r["metrics"]["guide_sweep"]["lower_mm"]>=2.
               and r["metrics"]["guide_sweep"]["uncertainty_um"]<=10. for r in subset):
            gap=min(r["metrics"]["guide_sweep"]["lower_mm"] for r in subset)
            worst=max(r["metrics"]["slip_mm"] for r in subset)
            scores[design,lip]=(int(design[-3:]),-gap,worst)
    if not scores:
        raise ValueError("No common target qualifies for the regression")
    return min(scores,key=scores.get)


def regression(g):
    design,lip=choose(g)
    assert (design,lip)!=BASE
    src=original(g)
    done=[r["initial"] for r in g["stempilot"]]
    for i in range(108,144):
        c=dict(src[i]["initial"],design=design,lip=lip)
        if c not in done:
            yield c


if __name__=="__main__":
    import sys
    if sys.argv[1:]==["select"]:
        from scripts.cloth_report import groups
        g=groups(INPUTS)
        print(choose(g))
        store("rimcheck",dict(common={},cases=list(regression(g))))
    else:
        store("rimtarget",dict(common={},cases=list(trials())))
