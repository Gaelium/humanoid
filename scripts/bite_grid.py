"""F36z and F44a. Resolution and hardware on the same uninterrupted surface."""
from itertools import product

import numpy as np
from scripts import wide_cloth
from scripts.grasp_trials import save


def refine():
    for c in wide_cloth.driven():
        assert c["order"]==2 and c["refit"]==5 and c["dt"]==1./48000
        mesh=[2*k-1 for k in c["mesh"]]
        np.testing.assert_allclose(np.asarray(c["size"])/(np.array(mesh)-1),.005)
        yield dict(c,mesh=mesh,dt=1./96000)


def edges():
    base=next(wide_cloth.driven())
    assert base["inset"]==.001 and base["series"]["speed"]==.015
    for mm,k,mu,load in product((64,44),(6500.,950.),(.78,1.1),(1.8,2.62)):
        d=dict(base,gather_probe=True)
        if mm==44:
            del d["strip_span"]
        if k!=6500.:
            d["nose_N_m"]=k
        if load!=1.8:
            d["preload"]=load
        d["face_mu"]=mu
        yield d


if __name__=="__main__":
    a,b=list(refine()),list(edges())
    assert len(a)==14 and len(b)==16
    for z in (a,b):
        for c in z:
            test=wide_cloth.check(c)
            print(c["model"],test["feasible"],test["reach_mm"],max(test["speed_ratios"]))
    save("widefine",{},a)
    save("bitegrid",{},b)
