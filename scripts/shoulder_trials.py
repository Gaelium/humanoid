"""F29c change only the length of the narrow front ahead of the broad backing."""
from robot.run import expand
from scripts.step_trials import rigid,store
from scripts.yaw_remote import remote

DEPTHS=(.010,.014,.018,.022)
SELECTION=(33,34,35,36,27,39)


def controls():
    original=expand(rigid(False))
    elevated=remote(True,False)
    return [original[i] for i in SELECTION]+[elevated[33]]


def trials():
    arms=controls()
    return [dict(r,cutback=d,rim_patch=True) for d in DEPTHS for r in arms]


if __name__=="__main__":
    store("tipreach",dict(common={},cases=trials()))
