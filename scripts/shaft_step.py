"""F36d. Refine successes and counterexamples on the same surface."""
from scripts.fold_step import reference
from scripts.grasp_trials import save

PICKS=(4,28,13,16,17,22,37,38,40,41,46)
LEVELS=({},dict(order=4),dict(mesh=[49,37]))


def cases():
    for edit in LEVELS:
        for i in PICKS:
            c=reference("rackpick",i)
            assert "series" in c
            yield dict(c,dt=1./96000,matched_case=i,**edit)


if __name__=="__main__":
    save("rackmesh",{},list(cases()))
