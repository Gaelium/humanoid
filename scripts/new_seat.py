"""Held-out start distribution with an unchanged 100 ms decision window."""
import json

from scripts.challenges import SCENES,assisted,store


def freeze():
    s=json.loads((SCENES/"tickseat.json").read_text())
    assert assisted("stick",31000,100)["cases"]==s["cases"]
    s["common"].update(probe_s=2.50)
    s["cases"]=assisted("stick",41000,100)["cases"]
    return s


if __name__=="__main__":
    store("stillseat",freeze())
