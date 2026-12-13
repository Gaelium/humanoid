"""F38b. Match the existing motor hypothesis on the jaw without changing control."""
from scripts.challenges import store
from scripts.wrist_trials import cases

MATCH=(24,25,26,27,48,49,50,51,72,73,74,75)


def trials():
    for losses in (False,True):
        for c in cases(MATCH):
            assert c["mode"]=="M"
            yield dict(c,wrist_plant=dict(model=c["series"]["plant"],losses=losses))


if __name__=="__main__":
    store("wristmass",dict(common={},cases=list(trials())))
