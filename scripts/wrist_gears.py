"""F38c. Same centers, two indexing choices, matched return pressure."""
from scripts.challenges import store
from scripts.wrist_inertia import trials as transfer
from robot.wrist_load import TEETH


def trials():
    active=[c for c in transfer() if c["wrist_plant"]["losses"]]
    for c in active:
        for change in ((0.,-.003) if c["tool"]=="swiffer" else (0.,)):
            for name in TEETH:
                a=dict(c,wrist_plant=dict(c["wrist_plant"],gears=name))
                if change:
                    a["park_down"]=c["park_down"]+change
                yield a


if __name__=="__main__":
    store("wristgear",dict(common={},cases=list(trials())))
