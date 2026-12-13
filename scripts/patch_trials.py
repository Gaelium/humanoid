"""F36g. Observe the same upper material on every mesh and pressure grid."""
from scripts.fold_step import reference
from scripts.grasp_trials import save
from scripts.shaft_step import LEVELS,PICKS

SELECTED=(16,22,37,40)


def cases():
    for k in range(len(LEVELS)):
        for case in SELECTED:
            c=reference("rackmesh",k*len(PICKS)+PICKS.index(case))
            assert c["matched_case"]==case
            yield dict(c,patch_audit=True)


if __name__=="__main__":
    save("patchcloth",{},list(cases()))
