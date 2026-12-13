"""G6a. Trial the same post, lift and wrist with a confined-space path."""
from scripts.challenges import store
from scripts.route_trials import scenes
from robot.run import expand

TARGETS=("bowl","plate","shelf","handoff","bin","rack")


def commands(c,clear=True):
    task=c["task"]
    details=dict(c,short_end="ab")
    if task in ("bowl","plate"):
        details.update(align=True,along=True,shallow=True,load_audit=True,landing="wrist")
    if task=="spoon":
        details.update(align=True,load_audit=True)
    if clear and task in TARGETS:
        details["clearance"]=True
    return details


def pairs(nominal):
    s=scenes(nominal)
    s["grid"].update(routes=[True],task=list(TARGETS))
    return dict(common={},cases=[commands(c) for c in expand(s)])


if __name__=="__main__":
    store("roomclear",pairs(False))
    store("homeclear",pairs(True))
