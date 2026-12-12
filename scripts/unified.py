"""F28c. One hand geometry, 700 new starts, three modes."""
import json
from random import Random

from scripts.challenges import SCENES,store,assisted,clean_pad,dishwasher,wash
from scripts.palm_relief import outboard


ROUTES=("stick","level","bevel","pad","load","unload","sink")
CONTROLS=("stillseat","levelseat","bevelseat","padcheck","loadcheck","unloadcheck","rimgate")


def sample(name,seed):
    if name=="sink":
        r=wash(seed,100)
        for row in r["cases"]:
            row["slider_scale"]=round(Random(row["seed"]+803271).uniform(.414,.506),7)
    elif name=="pad":
        r=clean_pad(seed,100)
    elif name in ("load","unload"):
        r=dishwasher(name,seed,100)
    else:
        r=assisted(name,seed,100)
    return r["cases"]


def assemble(name):
    i=ROUTES.index(name)
    s=json.loads((SCENES/(CONTROLS[i]+".json")).read_text())
    assert sample(name,s["cases"][0]["seed"])==s["cases"]
    s["cases"]=sample(name,61000+100*i)
    hardware=outboard()
    s["common"].update(hardware["common"],center_guides=hardware["grid"]["center_guides"][0])
    if name=="stick":
        s["common"].update(probe_force=1.07)
    return s


if __name__=="__main__":
    for name in ROUTES:
        store("unified"+name,assemble(name))
