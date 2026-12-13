"""F36s. Keep all fingers, grips and starting poses on the original center stack."""
from scripts.fold_step import reference
from scripts.grasp_trials import save

GRIDS=({},dict(dt=1./96000),dict(dt=1./96000,order=4),dict(dt=1./96000,mesh=[33,57]))
CLOCKS=("local","wire","early")


def start(i,k,level):
    if k not in CLOCKS or i not in (19,20):
        raise ValueError("Only matched powered centers")
    c=reference("twohands",i)
    assert c["task"]=="stack" and c["carry"]=="middle" and c["opening"]==.036
    assert c["mesh"]==[17,29] and c["order"]==2 and c["dt"]==1/48000
    assert c["series"]["spring"]=="staged" and "jaw_wire" not in c
    if k!="local":
        c.update(jaw_wire="three",jaw_tags="ab")
    if k=="early":
        c["series"]=dict(c["series"],spring="early")
    return dict(c,**GRIDS[level])


def cases():
    for k in CLOCKS:
        for level in range(4):
            if k=="local" and not level:
                continue
            for i in (19,20):
                yield start(i,k,level)


if __name__=="__main__":
    save("stackpower",{},list(cases()))
    save("stackmotor",{},[reference("twohands",i) for i in (18,19,20)])
