"""F34c. Move articles with the strongest repeatable switch setting."""
from scripts.whole_arm import matrix,expand,store
from scripts.series_trials import series
from scripts.series_refine import select
from scripts.cloth_report import groups
from scripts.rim_rate import cases as old

COMMANDS=(0,9,15,21,27,33,39,31,47,50)


def confirmed():
    f,v,coarse=select()
    fine=groups("seriesstep")["seriesstep"]
    for a,b in zip(coarse,fine,strict=True):
        assert a["initial"]|dict(dt=.00025)==b["initial"]
        assert not b["events"]
        m,n=a["metrics"],b["metrics"]
        assert abs(m["early_fast_mm"]-n["early_fast_mm"])<=.10
        assert abs(m["compress_mm"]-n["compress_mm"])<=.20
        assert all(abs(m["jaw_drive"][k]["speed_mm_s"]-n["jaw_drive"][k]["speed_mm_s"])<=2. for k in "ab")
    return f,v


def full(c,model,speed=.015,force=31.5,dt=.0005):
    d=series(c,plant=model,speed=speed,force=force,dt=dt)
    d.update(jaw_wait=2.)
    if d["model"]=="cycle":
        d.update(rim_patch=True,rim_clearance=.002,rim_bound=True)
    return d


def commands():
    for depth in (None,.014):
        ref=expand(matrix(depth))
        for i in COMMANDS:
            for plant in ("m1","m6"):
                yield full(ref[i],plant)


if __name__=="__main__":
    assert confirmed()==(31.5,.015)
    store("rimbound",dict(common={},cases=[dict(list(old())[-1],rim_bound=True)]))
    store("seriesarm",dict(common={},cases=list(commands())))
