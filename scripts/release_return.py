"""F36m and F38l. Remove working stroke by tightening the second engagement."""
from itertools import product
from scripts.wire_transfer import starts
from scripts.knee_trials import register,cases,SHIFTS
from scripts.challenges import store

SET=("early",100)
PICKS=(183,187,191,195,199,203)
VARIANTS=(("staged",.021),("middle",.021),("early",.021),("middle",.024))


def stops():
    yield from cases(SET)
    for shift in SHIFTS:
        yield from cases(SET,48000,shift)


def sticks():
    commands=starts("three",.25)
    for dt,(law,opening),i in product((.00025,.000125),VARIANTS,PICKS):
        c=commands[i]
        assert c["series"]["plant"]=="m6" and c["shoe"]=="stepped"
        assert c["tool"]=="stick" and c["series"]["spring"]=="staged"
        assert c["series"]["opening"]==.021 and c["local_gap"] and c["fast_switch"]
        yield dict(c,dt=dt,release_trace=True,series=dict(c["series"],spring=law,opening=opening))


if __name__=="__main__":
    register("earlystop",stops())
    store("lastpress",dict(common={},cases=list(sticks())))
