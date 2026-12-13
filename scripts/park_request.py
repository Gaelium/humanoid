"""F38r. Hold the supported tool under a smaller compressive load."""
from scripts.challenges import store
from scripts import press_edge
from scripts.press_broad import max_button,max_speed

LEVELS=(36,24,18)


def trials():
    for load in LEVELS:
        for c in press_edge.traces():
            if c["series"]["opening"]==.024:
                yield dict(c,park_request=load)


def choose(rows):
    if [r["initial"] for r in rows]!=list(trials()):
        raise ValueError("Incomplete parking comparison")
    for load in LEVELS[1:]:
        z=[r for r in rows if r["initial"]["park_request"]==load]
        if all(r["outcome"]=="pass" and max_button(r)<=1.50 and max_speed(r)<=36. for r in z):
            return load
    return None


def repeat(load):
    if load not in LEVELS[1:]:
        raise ValueError("No revised grip met development margins")
    for dt in (.00025,.000125):
        for c in press_edge.suite(press_edge.KEY):
            yield dict(c,dt=dt,park_request=load)


def controls(g):
    for before,after in zip(g["pressedge"][:8],g["parkload"][:8],strict=True):
        assert after["initial"]==dict(before["initial"],park_request=36)
        for k in ("assets_sha256","events","outcome","event_s"):
            assert before[k]==after[k]
        assert before["metrics"]=={k:v for k,v in after["metrics"].items() if k!="hold"}


if __name__=="__main__":
    import sys
    from scripts.cloth_report import groups
    g=groups("pressedge"+(" parkload" if len(sys.argv)>1 else ""))
    assert press_edge.choose(g["pressedge"]) is None
    if sys.argv[1:]==["expand"]:
        controls(g)
        selected=choose(g["parkload"])
        print("Selected upper hand N",selected)
        d=list(repeat(selected))
        assert len(d)==192
        store("parkall",dict(common={},cases=d))
    else:
        store("parkload",dict(common={},cases=list(trials())))
