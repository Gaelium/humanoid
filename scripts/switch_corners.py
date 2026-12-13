"""F38u. Keep the parked command and exercise structured tool uncertainty."""
from itertools import product
from scripts import park_request
from scripts.challenges import store
from scripts.cloth_report import groups

PICKS=(196,198)
EXTREMES=tuple(product((28,36),(-.4,.4),(-20,20),(1200.,1700.)))


def cases():
    for c in park_request.repeat(24):
        if c["matched_case"] not in PICKS:
            continue
        assert c["mode"]=="E" and c["seed"]==41095 and c["series"]["plant"]=="m1"
        for d,mark,offset,k in EXTREMES:
            yield dict(c,diameter=d/1000.,marked_diameter=round((d+mark)/1000.,7),
                       button_offset=offset/1000.,trigger_k=k,release_trace=True)


if __name__=="__main__":
    d=groups("parkall")["parkall"]
    assert all(not r["events"] and park_request.max_button(r)<=1.6 and
               park_request.max_speed(r)<=36. for r in d)
    x=max(d,key=park_request.max_button)
    assert x["initial"]["matched_case"]==198
    store("switchcorners",dict(common={},cases=list(cases())))
