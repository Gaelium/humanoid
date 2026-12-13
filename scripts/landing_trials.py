"""G5f. One slow approach, with and without force feedback, and a time-step check."""
from scripts.challenges import store
from scripts.lip_trials import lip


def placement(nominal=True,clock=False):
    s=lip(nominal)
    s["grid"].update(short_end=["","ab"],landing=["staged","wrist"])
    if clock or not nominal:
        s["grid"].update(short_end=["ab"],landing=["wrist"])
    if clock:
        s["common"].update(dt=.000125)
    return s


if __name__=="__main__":
    store("landseat",placement())
    store("landrooms",placement(False))
    store("landclock",placement(clock=True))
