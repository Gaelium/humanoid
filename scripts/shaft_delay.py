"""F36c. Compare more closing time with a stationary dwell at equal cycle length."""
from scripts.cloth_shaft import reference,testpoints
from scripts.grasp_trials import save


def cases():
    for i,c in enumerate(testpoints()):
        if c.get("series",{}).get("plant")!="m1" or c["opening"]!=.036:
            continue
        for gather,pause in ((0.,0.),(0.,1.4),(1.4,0.)):
            extra=.65 if gather+pause>0. else 0.
            yield dict(c,matched_case=i,observe_gather=True,
                       pinch_timing=dict(gather=gather,pause=pause,opening=extra),
                       duration=round(5.6+gather+pause+extra,2))


if __name__=="__main__":
    save("rackdelay",reference(),list(cases()))
