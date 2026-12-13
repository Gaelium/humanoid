"""F40m. Extend 96 support releases with the wake-up and dwell unchanged."""
from scripts.shoe_trials import cases
from scripts.challenges import store


def extended():
    return [dict(c,decay=True) for c in cases()]


if __name__=="__main__":
    store("seatdecay",dict(common={},cases=extended()))
