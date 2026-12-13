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


def revised(task,mode="M",dt=.00025):
    c=layout.trial(task,mode)
    c.update(maneuver="arc",dt=dt,load_control=task in ("scrubber","palmbrush"))
    if task=="scrubber":
        c["gain"]=.00024
    return c


def clock_cases():
    for dt in (.00025,.000125):
        for task in layout.FULL:
            yield revised(task,dt=dt)


def selected(task,mode="M",dt=.00025):
    c=revised(task,mode,dt)
    if task=="handoff":
        c["high_exit"]=True
    return c


def controls():
    for dt in (.00025,.000125):
        yield selected("handoff",dt=dt)
    for k in layout.FULL:
        yield selected(k,"E")


def sequence():
    from robot.home_sequence import scenario
    return [scenario(mode,dt) for mode in ("M","E") for dt in (.00025,.000125)]


if __name__=="__main__":
    store("homepilot",dict(common={},cases=pilot()))
    store("homerevisit",dict(common={},cases=list(revisit())))
    store("homeclock",dict(common={},cases=list(clock_cases())))
    store("homeexec",dict(common={},cases=list(controls())))
    store("kitchen",dict(common={},cases=sequence()))
    store("trayclear",dict(common={"tray_raise":.013},cases=sequence()))
    store("traytip",dict(common={"tray_raise":.028},cases=sequence()))
