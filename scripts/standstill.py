"""Return to full motion with a longer static contact interval."""
import json
from scripts.touch_wait import trigger
from scripts.challenges import SCENES,store


def cycles():
    rows=[]
    for seed in (31098,27020,18047):
        base=trigger(seed)
        del base["probe_only"]
        for mode in "MEA":
            rows.append(dict(base,mode=mode,probe_s=2.50))
    return dict(common={},cases=rows)


def vetoes():
    s=json.loads((SCENES/"tickfault.json").read_text())
    s["common"].update(probe_s=2.50,contact_record=True)
    return s


if __name__=="__main__":
    store("stillcycle",cycles())
    store("stillfault",vetoes())
