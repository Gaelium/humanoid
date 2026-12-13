"""G5b. Replace both rounded distal sections on the provisional outboard robot."""
from scripts.challenges import store
from scripts.route_trials import scenes


def short(nominal=True):
    s=scenes(nominal)
    s["common"]["short_end"]="ab"
    s["grid"]["routes"]=[True]
    return s


if __name__=="__main__":
    store("shortstow",short())
    store("shortrooms",short(False))
