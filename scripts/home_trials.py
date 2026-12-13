"""Freeze integrated development cases. No seed or level selection from outcomes."""
from robot import home_layout as layout
from scripts.challenges import store


def pilot():
    return [layout.trial(k) for k in layout.RIGID]


REVISION=("shelf","handoff","bowl","plate","spoon","scrubber")


def revisit():
    for task in REVISION:
        for method in (["clearance","opposed"] if task in ("bowl","plate") else ["clearance"]):
            yield dict(layout.trial(task),maneuver=method,load_control=task=="scrubber")


if __name__=="__main__":
    store("homepilot",dict(common={},cases=pilot()))
    store("homerevisit",dict(common={},cases=list(revisit())))
