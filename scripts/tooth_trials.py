"""F39d. Charge lost motion in the rack and angular spring separately."""
from itertools import product
from scripts.challenges import store

PLAY=(.02,.03,.06,.10,.20,.32)
ERROR=(0.,.02,.10)
SEGMENTS=(12,48)


def cases():
    return [dict(model="tooth",task="mesh",design="packed155",mode="M",seed=0,
                 play_mm=b,segments=n,error_mm=e) for n,b,e in product(SEGMENTS,PLAY,ERROR)]


def choice(rows):
    assert [r["initial"] for r in rows]==cases()
    for e in (.02,0.):
        options=[r for r in rows if r["initial"]["error_mm"]==e and r["initial"]["segments"]==48
                 and not set(r["events"]).difference({"play"})]
        if options:
            return min(options,key=lambda r:r["initial"]["play_mm"])
    raise ValueError("No certified prototype clearance")


if __name__=="__main__":
    store("toothfit",dict(common={},cases=cases()))
