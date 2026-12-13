"""F40p. Return a 36 mm marked tool with the switch 20 mm behind nominal."""
from itertools import product

from scripts.challenges import store
from scripts import switch_wide,guard_house


def rear(c):
    return (c["diameter"]==.036 and c["button_offset"]==-.020 and c["trigger_k"]==1200.
            and c["shoe"]=="stepped" and c["marked_diameter"] in (.0356,.0364))


def controls():
    return [z for z in switch_wide.cases() if z["dt"]==1/8000 and
            (rear(z) or switch_wide.worst(z) and z["mode"]!="A")]


def cases():
    source=controls()
    assert len(source)==4
    for c in source:
        registered=c["mode"]=="A"
        rates=(16000,) if registered else (4000,8000,16000)
        marks=(c["marked_diameter"],) if registered else (.0356,.0364)
        for h,error,k in product(rates,marks,(None,*guard_house.BUILD)):
            r=dict(c,dt=1./h,button_offset=-.020,marked_diameter=error)
            if k:
                r["build_mass"]=k
            assert rear(r)
            yield r


if __name__=="__main__":
    z=list(cases())
    assert len(z)==56
    store("returnswitch",dict(common={},cases=z))
