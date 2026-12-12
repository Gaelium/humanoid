"""Resolve the first borderline release and the stopped roller without resetting the drop."""
from scripts.fold_step import reference
from scripts.inspect_grips import entries,copies
from scripts.grasp_trials import save


def rows():
    for edit in ({},dict(order=4),dict(mesh=[49,65])):
        for i in (0,3,4,5,6,9,10):
            yield dict(reference("spreadgrip",i),dt=1/96000,**edit)


if __name__=="__main__":
    save("spreadstep",{},list(rows()))
    g=entries("spreadgrip")
    save("spreadfilm",{},copies([g[i] for i in (2,3,10,4)]))
