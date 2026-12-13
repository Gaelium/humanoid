"""F43d. Separate clock, mesh, pressure, diagonal and seam uncertainty."""
from scripts.garment_trials import cases
from scripts.grasp_trials import save

NOMINAL=(8,9,10,11)
FILM=(0,8,9,10,11,15)


def slow():
    return [dict(c,travel=2.) for c in cases()]


def refine():
    original=slow()
    for name,fields in (("time",dict(dt=1./96000)),("mesh",dict(dt=1./96000,pitch=5)),
                        ("pressure",dict(order=3)),("diagonal",dict(diagonal="shifted")),
                        ("soft",dict(seam_k=40000.)),("stiff",dict(seam_k=160000.))):
        for i in NOMINAL:
            c=original[i]
            assert (c["inset"],c["press_mm"],c["order"],c["dt"])==(.048,6,2,1./48000)
            if "seam_k" in fields and not c["sewn"]:
                continue
            yield name,i,dict(c,**fields)


if __name__=="__main__":
    a=slow()
    z=[c for _,_,c in refine()]
    assert len(z)==20
    save("cutcheck",{},z)
    save("cutfilm",{},[a[i] for i in FILM])
