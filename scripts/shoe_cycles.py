"""F40n. Reinforced rigid and flexible ends on the original wet cycles."""
from itertools import product
from scripts.load_profile import cases as original
from scripts.challenges import store


def variants():
    yield {}
    for support,zeta in product(("holes","land"),(.05,.20)):
        yield dict(flexible=dict(support=support,zeta=zeta))


def cases():
    source=[c for c in original() if c["build_mass"]=="guard"]
    assert len(source)==16
    # Interleave both clocks on identical starts for early stability information.
    source.sort(key=lambda c:(c["matched_case"],-c["dt"]))
    for j in range(0,len(source),2):
        for form in variants():
            for c in source[j:j+2]:
                yield dict(c,shield="backed",**form)


def fast():
    # Keep even the agreement controls, in original case order.
    for c in cases():
        if c["dt"]==1/8000:
            yield dict(c,dt=1/16000)


if __name__=="__main__":
    z=list(cases())
    assert len(z)==80
    store("shoecycle",dict(common={},cases=z))
    store("shoefast",dict(common={},cases=list(fast())))
