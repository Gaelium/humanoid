"""F36o–q. Change the discrete phase alone. Match rate, mesh and drive separately."""
from itertools import product
from scripts.fold_step import reference
from scripts.inset_band import DIST
from scripts.grasp_trials import save
from scripts.spring_transfer import pinch
from scripts.release_return import stops

CENTER=(56,61,66,71,76,81,86,91,101,111)
TEST=(76,81,86,91)
PHASE=("alternate","shifted")
GRIDS=({},dict(order=4),dict(mesh=[49,37]))


def control(d,layers):
    if d==61:
        return "rackinset",50+4*(layers-1)
    return "rackband",4*DIST.index(d)+2*(layers-1)


def coordinates(d,layers,diagonal):
    c=reference(*control(d,layers))
    assert c["inset_mm"]==d and c["layers"]==layers and c["series"]["plant"]=="m1"
    assert c["opening"]==.022 and c["order"]==2 and c["dt"]==1./48000
    assert c["mesh"]==[25,19] and "diagonal" not in c and diagonal in PHASE
    changes={} if diagonal=="alternate" else dict(diagonal=diagonal)
    return dict(c,patch_audit=True,face_trace=True,**changes)


def positions():
    for d,layers,phase in product(CENTER,(1,2),PHASE):
        yield coordinates(d,layers,phase)


def refinement():
    for grid,d,phase in product(GRIDS,TEST,PHASE):
        yield dict(coordinates(d,1,phase),dt=1./96000.,**grid)


def loads():
    for c in pinch():
        if c["series"]["spring"]=="middle":
            assert c["series"]["opening"]==.021
            yield dict(c,series=dict(c["series"],spring="early"))


if __name__=="__main__":
    save("rackphase",{},list(positions()))
    save("phasegrid",{},list(refinement()))
    save("earlycuda",dict(model="axis_check",task="shaft",design="packed155",device="cuda:0",
                          backend="Warp and native MuJoCo"),list(stops()))
    save("earlycloth",{},list(loads()))
