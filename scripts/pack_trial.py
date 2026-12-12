"""F30a package for the full and stepped working pads."""
import json
from scripts.challenges import SCENES,store
from robot.run import expand


def packed(short=False,pilot=True):
    s=json.loads((SCENES/"springarm.json").read_text())
    if short:
        s["common"]["shoe"]="stepped"
    if pilot:
        s["cases"]=[s["cases"][i] for i in (0,9,15,21,27,33,39,31,47,50)]
    s["common"]["design"]="packed"
    for r in s["cases"]:
        r["design"]="packed"
    return s


if __name__=="__main__":
    store("packfirst",dict(common={},cases=expand(packed())+expand(packed(True))))
