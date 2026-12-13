"""F39j. Quasistatic stop-distance screen on the 128 Early tolerance corners."""
import numpy as np

from .early_fit import Physical,STOP_TOL,combinations
from .pad_bridge import interval,errors,tolerance,DRAWING
from .series import SPRINGS
from .ledger import canonical,digest

SPEEDS=(4.5,15.,24.,36.)
LAGS=(1.,3.125,5.125,14.5,27.)
LEVELS=(2.3,31.5)


def evaluate(c):
    speed=c["rate_mm_s"]
    target=c["load_N"]
    lag=c["lag_ms"]
    if target not in LEVELS or speed not in SPEEDS or lag not in LAGS:
        raise ValueError("Unregistered stop test")
    if c["stop"]!=2.7 or c["profile"]!="gap" or c["second"]!="080B02":
        raise ValueError("Expected F39g layout 14")
    sensor=c["kg"]
    estimate=errors(sensor,"warm",.005,True,.78) if sensor else dict(bias_N=0.,coupling=0.)
    trip=interval(estimate,target)[1]
    g=Physical(c,combinations())
    stop=c["stop"]-STOP_TOL
    dashpot=speed*.001*SPRINGS["early"].drag
    assert trip>dashpot
    threshold=g.inverse(trip-dashpot)
    np.testing.assert_allclose(g.reaction(threshold)+dashpot,trip,atol=1.e-9,rtol=0.)
    # Time to each bound can be negative when under-reading alone violates it.
    cap=tolerance(target)[1]
    def remaining(bound):
        return (np.minimum(g.inverse(bound-dashpot),stop)-threshold)*1000./speed
    normal_ms=remaining(36.)
    task_ms=remaining(cap)
    distance=speed*lag*.001
    proposed=threshold+distance
    clipped=np.minimum(proposed,stop)
    high=g.reaction(clipped)+dashpot
    rest=high-dashpot
    hard=proposed>=stop
    over=(high>36.+1.e-9)|hard
    missed=(high>cap+1.e-9)|hard
    assert np.array_equal(over,lag>normal_ms+1.e-8)
    assert np.array_equal(missed,lag>task_ms+1.e-8)
    worst=int(np.argmin(normal_ms))
    result=dict(trip_N=trip,drag_N=dashpot,steady_N=trip-dashpot,
                underread_N=trip-target,latest_36_ms=normal_ms.min(),latest_task_ms=task_ms.min(),
                trip_min_mm=threshold.min(),trip_max_mm=threshold.max(),extra_mm=distance,
                worst_corner=worst,variation=g.variation[worst],
                limit_mm=stop,stop_margin_mm=(stop-proposed).min(),
                elastic_plus_drag_N=high.max(),elastic_N=rest.max(),bounded_peak_N=None if hard.any() else high.max(),
                stop_count=hard.sum(),task_count=missed.sum(),force_count=over.sum(),task_N=cap,
                corners=len(threshold),to_hard_stop_ms=(stop-threshold).min()*1000./speed,
                retained_limit_N=g.reaction(stop).max())
    flags=[k for k,v in (("hard_contact",hard),("force",over),("task",missed)) if v.any()]
    return result,flags


def solve(c,row,capture=None):
    m,flags=evaluate(c)
    signature=[DRAWING,c["first"],c["second"],c["profile"],c["stop"],STOP_TOL]
    row.update(metrics=m,events=flags,assets_sha256=digest(canonical(signature).encode()),
               outcome="fail" if flags else "pass",cause="mechanical" if flags else "none")
