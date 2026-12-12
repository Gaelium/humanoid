"""Rim traces on paired loads and proposed finger shoulders."""
from scripts.rack_times import EXTRA,store,expand,matrix


def cases(light=False):
    for depth in (None,.010,.014):
        base=expand(matrix(depth))
        for i in ((27,28) if light else (30,31,33,34)):
            yield dict(base[i],jaw_wait=EXTRA,jaw_drive="voltage",rim_patch=True,rim_clearance=.002,
                       jaw_clock=dict(period=.001,feedback="exact"))
    if light:
        return
    for dt in (.0005,.00025):
        for i in (30,31):
            yield dict(expand(matrix())[i],jaw_wait=EXTRA,jaw_drive="voltage",rim_patch=True,
                       rim_clearance=.002,jaw_clock=dict(period=.001,feedback="exact"),dt=dt)
    yield dict(expand(matrix(.010))[34],rim_patch=True,rim_clearance=.002,jaw_drive="audit")


if __name__=="__main__":
    store("rimrate",dict(common={},cases=list(cases())))
    store("rimlight",dict(common={},cases=list(cases(True))))
