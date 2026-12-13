"""F26e. Frame-zero sensitivity on the original training prefix only."""
from scripts.challenges import store
from scripts.grasp_trials import save
from scripts import marker_force,startup_trials

WIDTHS=(0,9)
RADII=(0,.25,1,2)
PAIRS=[(w,r) for w in WIDTHS for r in RADII if w or r]


def revised(c,pair):
    assert c["initial_state"]=="fit" and pair in PAIRS
    return dict(c,initial_state="patch",sigma_mm=pair[0],bound_mm=pair[1])


def cases():
    for pair in PAIRS:
        for c in list(marker_force.cases())[1::2]:
            yield revised(c,pair)


def choices(g):
    assert [r["initial"] for r in g["footprint"]]==list(cases())
    baseline=g["markerload"][1::2]
    assert len(baseline)==9
    def worst(rows):
        return tuple(max(r["metrics"][k] for r in rows) for k in ("free_speed","strain"))
    speed,strain=worst(baseline)
    eligible=[]
    for j,pair in enumerate(PAIRS):
        z=g["footprint"][9*j:9*(j+1)]
        assert len(z)==9
        u,s=worst(z)
        if (all(r["outcome"]=="pass" and r["metrics"]["startup"]["anchor_um"]<=2001. for r in z)
                and u<speed and s<strain):
            eligible.append((u,s,pair[1],pair[0]))
    if not eligible:
        return []
    _,_,r,w=min(eligible)
    answer=[(w,r)]
    if w and r and any(y==r and x==0 for _,_,y,x in eligible):
        answer.append((0,r))
    return answer


def motions(selected,cpu=False):
    design=startup_trials
    for pair in selected:
        if cpu:
            yield revised(list(design.inputs(3,design.GRIDS[1],"cpu"))[1],pair)
        else:
            for c in list(design.cases())[1::2]+[list(design.inputs(3,(65,97,96000)))[1]]:
                yield revised(c,pair)


if __name__=="__main__":
    import sys
    if sys.argv[1:]==["expand"]:
        from scripts.cloth_report import groups
        selected=choices(groups("markerload footprint"))
        print("Chosen patch width and bound",selected)
        if selected:
            save("footmotion",{},list(motions(selected)))
            save("footcpu",{},list(motions(selected,True)))
    else:
        store("footprint",dict(common={},cases=list(cases())))
