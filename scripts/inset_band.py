"""F36f. Complete the 10 mm lattice and shift the contact by half of one cell."""
from scripts.fold_step import reference
from scripts.grasp_trials import save

DIST=(51,71,81,91,101,111,56,66,76,86)
STARTS=(50,51,54,55)


def cases():
    for d in DIST:
        for i in STARTS:
            c=reference("rackinset",i)
            assert c["inset_mm"]==61 and c["opening"]==.022
            yield dict(c,inset_mm=d,center=[(d-120)/1000.,0.])


if __name__=="__main__":
    save("rackband",{},list(cases()))
