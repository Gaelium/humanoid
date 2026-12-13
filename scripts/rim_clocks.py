"""F38k. A crossed pair of fixed bus delays in two 220 mm disc motions."""
from itertools import product

from scripts.drive_transfer import bases,command
from scripts.challenges import store
from scripts.wire_trials import modify

CLOCKS=("loop","wrist","shared_only","three")
PICKS=(111,135)


def cases():
    data=bases()
    for dt,tag,i in product((.00025,.000125),CLOCKS,PICKS):
        c=data[i]
        assert c["mode"]=="M" and c["series"]["plant"]=="m6"
        assert c["lip"]==.028 and c["radius"]==.11 and c["shoe"]=="stepped"
        yield dict(modify(command(c),tag),carry_ratio=8,dt=dt)


if __name__=="__main__":
    store("rimclocks",dict(common={},cases=list(cases())))
