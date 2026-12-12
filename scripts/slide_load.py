"""Matched axial bearing width and dry guide loss diagnostics."""
import json
from scripts.challenges import SCENES,store
from scripts.nose_trials import draw
from scripts.touch_wait import trigger
from robot.run import expand


def contact_width():
    return dict(common=dict(shoe="round_pair",contact_record=True),
                grid=dict(shoe_span=[.072,.044,.020]),cases=list(draw()))


def guide():
    new=expand(json.loads((SCENES/"stillseat.json").read_text()))
    cases=[]
    for seed in (41066,41095,41023,41090,41045,31098,27020,18047):
        base=next(x for x in new if x["seed"]==seed) if seed>=41000 else trigger(seed)
        for mode in "MEA":
            c=dict(base,mode=mode,probe_s=2.5,probe_only=True,contact_record=True)
            del c["probe_force"]
            cases.append(c)
    return dict(common={},grid=dict(slide_friction=[.28,.10],probe_force=[1.25,1.07]),cases=cases)


if __name__=="__main__":
    store("nosewidth",contact_width())
    store("guideloss",guide())
