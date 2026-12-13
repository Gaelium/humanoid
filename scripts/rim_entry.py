"""G5d. Same nominal plate and bowl, vertical vs wall-following insertion."""
from scripts.challenges import store
from scripts.rim_trials import aligned


def entry():
    s=aligned(True)
    s["common"].update(load_audit=True)
    s["grid"].update(task=["bowl","plate"],short_end=["","ab","a"],along=[False,True])
    return s


def stem():
    s=aligned(True)
    s["common"].update(load_audit=True)
    s["grid"].update(task=["spoon"],dt=[.00025,.000125])
    return s


if __name__=="__main__":
    store("rimpath",entry())
    store("stemcheck",stem())
