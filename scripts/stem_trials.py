"""F37a. Test added distance from the moving guide on the paired unload route."""
import json

from scripts.challenges import SCENES,store

HANDS=("packed","packed155","packed159")


def cases():
    base=json.loads((SCENES/"loadedhand.json").read_text())["cases"]
    order=[137,139,141,143,142,136,138,140,132,133,134,135]
    for i in order:
        c=base[i]
        assert c["design"]=="packed" and c["task"]=="unload" and c["seed"]==24000
        for hand in HANDS:
            yield dict(c,design=hand,guide_sweep=True,matched_case=i)


if __name__=="__main__":
    store("stempilot",dict(common={},cases=list(cases())))
