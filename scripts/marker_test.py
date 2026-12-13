"""F26f. No time or shape alignment of the score."""
from scripts.fold_step import reference
from scripts.grasp_trials import save

SELECTION=(0,4,8,12,5,6,7)


def cases(cpu=False):
    for i in SELECTION[:1] if cpu else SELECTION:
        c=reference("footmotion",i)
        assert c["initial_state"]=="patch" and c["sigma_mm"]==0 and c["bound_mm"]==2.
        yield dict(c,device="cpu" if cpu else "cuda:0",decompose=True,parent_case=i)


if __name__=="__main__":
    save("errorcpu",{},list(cases(True)))
    save("errordrive",{},list(cases()))
