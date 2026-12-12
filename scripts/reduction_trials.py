"""F35a paired audit of the four nonmatching F27d recordings."""
from scripts.fold_step import reference
from scripts.grasp_trials import save

STARTS=(2,3,10,4)


def cases():
    for trial in range(3):
        for i in STARTS:
            for mode in (("float","fixed") if trial!=1 else ("fixed","float")):
                yield dict(reference("spreadgrip",i),accumulation=mode,trace_digest=True)


if __name__=="__main__":
    save("sumrepeat",{},list(cases()))
