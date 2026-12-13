"""F39q. Exchange fitted play on adverse low and high transmissions."""
from scripts import pin_bins,pin_trials
from scripts.challenges import store

PAIRS={**{k:v for k,v in pin_bins.PAIRS.items() if k!="Original"},"Matched":("opp_low","opp_high")}
PHASES=((8,"a"),(48,"a"),(48,"b"))
STATIONS=(0,-50,50)


def subset():
    for c in pin_bins.cases():
        s=c["series"]
        if s["cartridge"] in pin_bins.PAIRS["Original"] or c["shift_um"] not in STATIONS:
            continue
        yield c


def old():
    controls=list(pin_trials.cases())
    for i in (397,413):
        yield controls[i]
    for c in subset():
        if c["shift_um"]==0 and c["series"]["cartridge"] in PAIRS["Selected + geometry"]:
            yield c


def new():
    keys={(c["series"]["plant"],c["pulse"],c["jaw_tags"],round(.001/c["dt"])):c
          for c in pin_trials.cases() if not c["series"].get("cartridge")}
    for khz,slot in PHASES:
        for c in subset():
            s=c["series"]
            base=keys[s["plant"],c["pulse"],slot,khz]
            h=dict(base,series=s,shift_um=c["shift_um"])
            if khz==48:
                yield h
            else:
                assert h==c
            if s["cartridge"] in PAIRS["Selected + geometry"]:
                i=PAIRS["Selected + geometry"].index(s["cartridge"])
                yield dict(h,series=dict(s,cartridge=PAIRS["Matched"][i]))


def cases():
    for seq in (old,new):
        for c in seq():
            yield dict(c,count_trace=True)


if __name__=="__main__":
    d=list(cases())
    assert len(list(old()))==66 and len(d)==1410
    store("pinmatch",dict(runtime="accelerated",cpu_rigid=True,common=pin_bins.COMMON,cases=d))
