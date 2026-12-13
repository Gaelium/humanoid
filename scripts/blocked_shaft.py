"""F39k and l. Hold the F39j trigger states fixed while adding shaft inertia."""
from itertools import product
from scripts import spring_variants
from scripts.challenges import store
from robot.load_stop import LEVELS,SPEEDS
from robot.rack import EFFICIENCY

MODES=[(p,m) for p in ("m1","m6") for m in ("coast","damp","brake")]
MODES.extend([("plate","light"),("plate","heavy")])


def compressions():
    base=spring_variants.cases()[14]
    for kg,lag,load,speed,(plant,method) in product((0,10),(0.,5.125),LEVELS,SPEEDS,MODES):
        yield dict(base,model="shaft_stop",kg=kg,load_N=load,rate_mm_s=speed,lag_ms=lag,
                   plant=plant,method_stop=method)


def intervals():
    for threshold,eta,error in product((31.5,28.35,20.),(1.,.91,EFFICIENCY),(0.,.01,.02,.05,.10)):
        yield dict(model="shaft_stop",design="packed155",seed=0,mode="M",task="setting",
                   load_N=threshold,eta=eta,error=error)


if __name__=="__main__":
    store("inertstop",dict(common={},cases=list(compressions())))
    store("triplimit",dict(common={},cases=list(intervals())))
