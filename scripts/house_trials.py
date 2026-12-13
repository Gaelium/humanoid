"""The G6d machine, including fixed decisions for the coming transfer benchmark."""
from robot.run import expand
from scripts.challenges import store
from scripts.route_trials import scenes
from scripts.clearance_trials import commands
from scripts.home_trials import sequence


def robot(c):
    c=commands(c)
    if c["task"] in ("handoff","shelf","rack","bowl","plate"):
        c.update(carrier=True)
    if c["task"]=="handoff":
        c.update(upward=True)
    if c["task"] in ("bowl","plate"):
        c.update(trim_force=True)
    return c


def suite(nominal):
    s=scenes(nominal)
    s["grid"]["routes"]=[True]
    return dict(common={},cases=[robot(c) for c in expand(s)])


def variations():
    return dict(common={},cases=[dict(c,mode="E") for c in suite(False)["cases"]])


def chained():
    return dict(common=dict(tray_raise=.028,low_return=True,swing=True,neutral=True,short_end="ab"),
                cases=[dict(c,design="outboard155") for c in sequence()])


if __name__=="__main__":
    store("twinhome",suite(True))
    store("twinrooms",suite(False))
    store("twintray",chained())
    store("twincontrol",variations())
