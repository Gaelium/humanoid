"""F40c. All assisted tracked unloads, both mass allowances, three clocks."""

from scripts.challenges import store
from scripts.plate_guard import cases as previous


def selected():
    for c in previous():
        if c.get("build_mass") in ("guard","margin") and c["task"]=="unload" and c["dt"]==.00025:
            yield c


def cases():
    source=list(selected())
    # First evaluate both mass profiles at the known minimum.
    source.sort(key=lambda c:(c["matched_case"]!=139,c["matched_case"]))
    for c in source:
        for hz in (4000,8000,16000):
            yield dict(c,dt=1./hz,cover_probe=True)


if __name__=="__main__":
    z=list(cases())
    assert len(z)==48 and z[0]["matched_case"]==139
    store("covercheck",dict(common={},cases=z))
