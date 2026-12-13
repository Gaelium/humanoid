"""F26c. Inspect the original interpolation and the frame-zero elastic minimum."""
from scripts.fold_step import reference
from scripts.grasp_trials import save

CHOICES=(3,7,11,15)
GRIDS=((17,25,24000),(33,49,48000),(33,49,96000))


def inputs(i,setting,device="cuda:0"):
    x,y,hz=setting
    c=reference("hangwide",i)
    assert c["frames"]==600 and c["skin"]==.0045
    for mode in ("bilinear","fit"):
        yield dict(c,device=device,mesh=[x,y],dt=1./hz,initial_state=mode,setting=i)


def cases():
    for grid in GRIDS:
        for i in CHOICES:
            yield from inputs(i,grid)


if __name__=="__main__":
    save("hanginit",{},list(cases()))
    save("initcpu",{},list(inputs(3,GRIDS[1],"cpu")))
    save("initfine",{},list(inputs(3,(65,97,96000))))
