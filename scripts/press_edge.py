"""F38q. Inspect both sides of the speed-margin miss before any new regression."""
from scripts.challenges import store
from scripts.press_broad import cases as suite,max_button,max_speed

KEY=("early",.024)
LIMITS=(24,25,26)


def traces():
    commands=list(suite(KEY))
    for u in LIMITS:
        for dt in (.00025,.000125):
            for c in commands:
                if c["matched_case"] not in range(196,200):
                    continue
                assert c["mode"]=="E" and c["seed"]==41095
                yield dict(c,series=dict(c["series"],opening=u/1000.),dt=dt,release_trace=True)


def choose(rows):
    if [r["initial"] for r in rows]!=list(traces()):
        raise ValueError("Need the full rate comparison")
    for u in LIMITS[1:]:
        z=[r for r in rows if r["initial"]["series"]["opening"]==u/1000.]
        if len(z)==8 and all(r["outcome"]=="pass" and max_button(r)<=1.50 and max_speed(r)<=36.
                             for r in z):
            return u
    return None


def repeat(u):
    if u not in LIMITS[1:]:
        raise ValueError("Inspect clocks before changing commands")
    for dt in (.00025,.000125):
        for c in suite(KEY):
            yield dict(c,dt=dt,series=dict(c["series"],opening=u/1000.))


if __name__=="__main__":
    import sys
    if sys.argv[1:]==["expand"]:
        from scripts.cloth_report import groups
        data=groups("pressbroad pressedge")
        assert len(data["pressbroad"])==192 and max(map(max_button,data["pressbroad"]))>1.60
        u=choose(data["pressedge"])
        print("Selected slew in mm/s",u)
        store("pressall",dict(common={},cases=list(repeat(u))))
    else:
        store("pressedge",dict(common={},cases=list(traces())))
