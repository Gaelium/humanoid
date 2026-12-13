"""F38c. Same centers, two indexing choices, matched return pressure."""
from scripts.challenges import store
from scripts.wrist_inertia import trials as transfer


def trials():
    active=[c for c in transfer() if c["wrist_plant"]["losses"]]
    for c in active:
        for change in ((0.,-.003) if c["tool"]=="swiffer" else (0.,)):
            for name in ("stock","pair","three"):
                a=dict(c,wrist_plant=dict(c["wrist_plant"],gears=name))
                if change:
                    a["park_down"]=c["park_down"]+change
                yield a


def intermediate():
    for c in trials():
        if c["wrist_plant"]["gears"]=="pair" and c.get("park_down",0.)>=0.:
            for name in ("mid","near"):
                yield dict(c,wrist_plant=dict(c["wrist_plant"],gears=name))


if __name__=="__main__":
    store("wristgear",dict(common={},cases=list(trials())))
    store("wristmid",dict(common={},cases=list(intermediate())))
