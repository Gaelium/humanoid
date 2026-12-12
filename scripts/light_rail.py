"""Recheck a lighter moving brush on both disc sizes and on vetoes."""
import json
from scripts.challenges import SCENES,store


def controls():
    s=json.loads((SCENES/"washview.json").read_text())
    s["common"].update(slider_scale=.46,brush_record=True)
    s["cases"]=[s["cases"][i] for i in (0,2,4,17,73,75)]
    return s


def faults():
    s=json.loads((SCENES/"washfault.json").read_text())
    s["common"].update(slider_scale=.46,brush_record=True)
    return s


if __name__=="__main__":
    store("washlight",controls())
    store("lightveto",faults())
