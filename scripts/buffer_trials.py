"""Additional centering force near each end of travel."""
from scripts.palm_relief import outboard,store
from scripts.center_trials import floating

CASES=(1,6,13,16,31,35,47,50,53)


def spring(dead,rate):
    g=floating(680.)
    g["b"].update(dead=dead,helper=rate)
    return g


def pilot():
    s=outboard()
    s["cases"]=[s["cases"][i] for i in CASES]
    s["grid"]["center_guides"]=[spring(d,k) for d in (.002,.0023) for k in (12000.,24000.)]
    return s


if __name__=="__main__":
    store("endload",pilot())
