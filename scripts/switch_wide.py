"""F38y. Transfer all stepped registered switches and refine the worst case."""
from scripts import switch_auto,switch_corners,common_nose,park_request
from scripts.cloth_report import groups
from scripts.challenges import store


def worst(c):
    return (c["shoe"]=="stepped" and c["diameter"]==.036 and c["button_offset"]==.020 and
            c["trigger_k"]==1200. and c["marked_diameter"]==.0356)


def cases():
    for c in switch_auto.cases():
        if c["shoe"]=="stepped":
            yield common_nose.update(c)
    for c in park_request.repeat(24):
        if c["matched_case"] not in (194,198,202):
            continue
        a=dict(c,diameter=.036,marked_diameter=.0356,trigger_k=1200.,button_offset=.020,release_trace=True)
        if c["mode"]!="A":
            yield common_nose.update(a)
        if c["dt"]==.000125:
            yield dict(common_nose.update(a),dt=.0000625)


if __name__=="__main__":
    z=groups("switchauto")["switchauto"]
    assert [r["initial"] for r in z]==list(switch_auto.cases())
    assert max(z,key=park_request.max_button)["case"]==26 and worst(z[26]["initial"])
    a=list(cases())
    assert len(a)==39 and sum(worst(c) for c in a)==9
    store("wideswitch",dict(common={},cases=a))
