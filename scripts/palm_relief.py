"""F28b rear plate resized to clear the post under floor loading."""
from scripts.bridge_trials import raised,store


def outboard(pilot=False):
    s=raised()
    s["common"]["palm_relief"]=True
    if pilot:
        s["cases"]=[s["cases"][i] for i in (0,9,15,21,27,33,39)]
    return s


if __name__=="__main__":
    store("platefirst",outboard(True))
    store("clearpalm",outboard())
