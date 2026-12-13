"""F36r. Hold the wrist path and all hand dimensions during closing-rate changes."""
from scripts.two_drives import make
from scripts.grasp_trials import save

RATES=(15,18,21,24,27)


def edges():
    for drive in ("direct","m1","m6"):
        yield dict(make(1,.036,drive),gather_probe=True)
    for family in ("staged","early"):
        for rate in (RATES[1:] if family=="staged" else RATES):
            for drive in ("m1","m6"):
                c=make(1,.036,drive)
                spring=dict(c["series"],speed=rate/1000.,spring=family)
                wire=dict(jaw_wire="three",jaw_tags="ab") if family=="early" else {}
                yield dict(c,series=spring,gather_probe=True,**wire)


if __name__=="__main__":
    save("gatheredge",{},list(edges()))
