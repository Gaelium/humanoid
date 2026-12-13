"""G3c. Preserve the actual closed-loop originals, not a kinematic reconstruction."""
from scripts.hybrid_trials import defaults,trial
from scripts.challenges import store
from scripts.laundry_trials import coupling
from robot.run import expand


def joined():
    return dict(runtime="accelerated",common=defaults(),
                cases=[trial("ab",2),trial("",4,task="towel")])


def native():
    return dict(common={},cases=[expand(coupling())[1]])


def fine():
    return dict(runtime="accelerated",common=dict(defaults(),checkpoints=True),
                cases=[trial("ab",2,task="towel")])


def match():
    return dict(runtime="accelerated",common=dict(defaults(),checkpoints=True),
                cases=[trial("",2,task="towel")])


def miss():
    return dict(runtime="accelerated",common=defaults(),cases=[trial("ab",4,task="towel")])


if __name__=="__main__":
    for name,cases in (("joinfilm",joined()),("loosefilm",native()),("towelfine",fine()),
                       ("towelwide",match()),("tipfilm",miss())):
        store(name,cases)
    store("towelband",dict(fine(),replaces="towelfine"))
    store("towelmate",match())
    store("joinmesh",dict(joined(),replaces="joinfilm",retain=[0]))
    store("tipmesh",miss())
