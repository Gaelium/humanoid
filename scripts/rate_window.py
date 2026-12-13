"""F39z. Test finite, independently measurable rate bands."""
from functools import lru_cache
from itertools import product

from robot.ledger import canonical
from robot.pin_law import Pin
from robot.series import SPRINGS
from scripts import pin_gap as trial,match_report
from scripts.challenges import store
from scripts.cloth_report import groups

EARLIER={"t":"pingap","u":"pinguide"}
OFFSETS=(-43.75,43.75,-18.75,18.75)


@lru_cache(maxsize=2)
def bounds(rule):
    pool=[]
    for k in trial.keys(rule):
        if k[2]<"2" or k[3]>"2":
            continue
        p=Pin(k)
        pool.append((k,[p.load(SPRINGS["early"].travel(t)) for t in trial.LOADS]))
    assert len(pool)==6561
    return tuple((fn(pool,key=lambda z:z[1][j])[0],t)
                 for j,t in enumerate(trial.LOADS) for fn in (min,max))


def controls(rule):
    for phase,shift,m,(k,t) in product(trial.pin_match.PHASES,trial.pin_phase.SHIFTS,trial.MOTORS,bounds(rule)):
        yield trial.scene(k,t,m,shift,*phase)


def reserved(rule):
    for i,(a,b) in enumerate(product(range(3),repeat=2)):
        for h in (0,1):
            phase=OFFSETS[(2*i+h)%4]
            # Each geometry level appears three times per nine-condition schedule.
            code=(a+2,b,(a+b+h)%3,(a-b+2*h)%3,(b+1+h)%3,(a+2-h)%3,
                  (2*a+b+1-h)%3,(2*a+2*b+2+h)%3)
            yield rule+"_"+"".join(map(str,code)),phase


def fresh():
    for (k,x),(l,y) in zip(reserved("t"),reserved("u"),strict=True):
        assert x==y and k[2:]==l[2:]
        for m,t,name in product(trial.MOTORS,trial.LOADS,(k,l)):
            yield trial.scene(name,t,m,x,48,"b")


def lookup(g):
    return {canonical(r["initial"]):r for name in EARLIER.values() for r in g[name]}


def cases(g):
    prior=lookup(g)
    for rule in EARLIER:
        for c in controls(rule):
            if canonical(match_report.initial(c)) not in prior:
                yield c
    yield from fresh()


if __name__=="__main__":
    g=groups("pingap pinguide")
    z=list(cases(g))
    assert len({canonical(c) for c in z})==len(z)
    print("identical controls",1152-len(z))
    store("ratewindow",dict(runtime="accelerated",cpu_rigid=True,common=trial.pin_bins.COMMON,cases=z))
