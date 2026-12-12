"""Matched reproduction of a sub-control-period high brush force."""
import json

from scripts.challenges import SCENES,store


def impact():
    cases=json.loads((SCENES/"washview.json").read_text())
    a=cases["cases"][17]
    assert a["seed"]==38017
    spring=round(.75*a["spring"],7)
    choices=[{},dict(spring=spring),dict(descent=.08),dict(slider_scale=.46),dict(bristle_s=.009),
             dict(slider_scale=.46,spring=spring)]
    return dict(common=dict(cases["common"],brush_record=True),
                cases=[dict(a,option=i,**k) for i,k in enumerate(choices)],
                grid=dict(dt=[.001,.0005],mode=["M","E","A"]))


if __name__=="__main__":
    store("washshock",impact())
