"""F39x. Static selection and new stop phases in the interior."""
from functools import lru_cache
from itertools import product

from robot.pin_law import Pin
from robot.series import SPRINGS
from scripts import pin_bins,pin_match,pin_phase,pin_trials
from scripts.challenges import store

LOADS=(1.07,2.3,20.,31.5)
MOTORS=("m1","m6")
RULES=("t","u")
GROUPS=("opposed","balanced")
INTERNAL=("13010201","31212021","22111111","13120200",
          "31002022","22101202","12022110","23011021",
          "32100122","21121000","13122011","31200212")
NEW_SHIFTS=(-31.25,-6.25,6.25,31.25)


def keys(rule):
    assert rule in RULES
    for a,b in product(range(5),repeat=2):
        if (a-2)*(b-2)>0:
            continue
        for rest in product("012",repeat=6):
            yield f"{rule}_{a}{b}"+"".join(rest)


def balanced(key):
    return int(key[2])+int(key[3])==4


def prediction(key,t):
    return Pin(key).load(SPRINGS["early"].travel(t))


@lru_cache(maxsize=2)
def bounds(rule):
    values=[]
    for k in keys(rule):
        p=Pin(k)
        values.append((k,[p.load(SPRINGS["early"].travel(t)) for t in LOADS]))
    assert len(values)==12393
    results=[]
    for group in GROUPS:
        subset=[(k,x) for k,x in values if group=="opposed" or balanced(k)]
        assert len(subset)==(12393 if group=="opposed" else 3645)
        for j,t in enumerate(LOADS):
            for fn in (min,max):
                k,x=fn(subset,key=lambda v:v[1][j])
                results.append((group,t,"low" if fn is min else "high",k,x[j]))
    return tuple(results)


def selected(rule):
    return tuple(dict.fromkeys((k,t) for group,t,direction,k,x in bounds(rule)))


@lru_cache(maxsize=1)
def base():
    return {(round(.001/c["dt"]),c["jaw_tags"],c["series"]["plant"],c["pulse"]):c
            for c in list(pin_trials.cases())[:32]}


def scene(k,t,m,shift,khz,slot):
    c=base()[khz,slot,m,t]
    s=dict(c["series"],cartridge=k,pin_inverse=False)
    assert s["spring"]=="early" and s["scale_um"]==100
    return dict(c,series=s,shift_um=shift,count_trace=True)


def cases(rule):
    for phase,shift,m,(k,t) in product(pin_match.PHASES,pin_phase.SHIFTS,MOTORS,selected(rule)):
        yield scene(k,t,m,shift,*phase)


def interior():
    for i,key in enumerate(INTERNAL):
        for m,t,rule in product(MOTORS,LOADS,RULES):
            yield scene(rule+"_"+key,t,m,NEW_SHIFTS[i%4],48,"b")


if __name__=="__main__":
    for name,seq in (("pingap",cases("t")),("pinguide",cases("u")),("pininside",interior())):
        data=list(seq)
        assert len(data)==len(set(map(repr,data)))
        store(name,dict(runtime="accelerated",cpu_rigid=True,common=pin_bins.COMMON,cases=data))
