"""F39p. Check signed errors in spring rate and orbit on shifted stops."""
from itertools import product
from scripts.challenges import store
from scripts.knee_trials import SCALE,SHIFTS
from scripts.pin_trials import cases as controls

PAIRS={"Original":("soft","hard"),"Selected":("bin_low","bin_high"),
       "Selected + geometry":("dim_low","dim_high")}
COMMON=dict(model="pin_bench",task="shaft",design="packed155",device="cpu",backend="Native MuJoCo")


def cases():
    base=[c for c in controls() if c["dt"]==.000125 and c["jaw_tags"]=="a"
          and c["series"].get("cartridge") in PAIRS["Original"]]
    assert len(base)==32
    for pair,scale,shift in product(PAIRS.values(),SCALE,SHIFTS):
        for c in base:
            s=c["series"]
            k=PAIRS["Original"].index(s["cartridge"])
            yield dict(c,shift_um=shift,series=dict(s,cartridge=pair[k],scale_um=scale))


if __name__=="__main__":
    d=list(cases())
    assert len(d)==960
    store("pinbins",dict(runtime="accelerated",cpu_rigid=True,common=COMMON,cases=d))
