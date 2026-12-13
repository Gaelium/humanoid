"""F38w. Keep the physical switch while changing execution and integration."""
from scripts.challenges import store
from scripts import park_request,switch_corners
from scripts.cloth_report import groups


def marginal(c):
    return c["diameter"]==.036 and c["button_offset"]==-.020 and c["trigger_k"]==1200.


def cases():
    for c in park_request.repeat(24):
        i=c["matched_case"]
        if i not in (192,194,196,198):
            continue
        for mark in (.0356,.0364):
            d=dict(c,diameter=.036,marked_diameter=mark,button_offset=-.020,
                   trigger_k=1200.,release_trace=True)
            if c["mode"]=="M":
                yield d
            if c["dt"]==.000125:
                yield dict(d,dt=.0000625)


if __name__=="__main__":
    g=groups("switchcorners")["switchcorners"]
    assert list(switch_corners.cases())==[r["initial"] for r in g]
    assert [r["case"] for r in g if park_request.max_button(r)>1.5]==[24,28]
    x=list(cases())
    assert len(x)==16
    store("switchref",dict(common={},cases=x))
