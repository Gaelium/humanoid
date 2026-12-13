"""Retain the prototype and two borderline clearance cases."""
from scripts.tooth_trials import cases
from scripts.challenges import store

PICKS=(18,25,28)


def trials():
    return [dict(cases()[i],refine=8,prior=i) for i in PICKS]


if __name__=="__main__":
    store("gearstep",dict(common={},cases=trials()))
