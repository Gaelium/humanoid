"""Moving second view on the nine earlier starts."""
from scripts.challenges import store
from scripts.recovery_trials import case,OBJECTS,TIMES


def all_cases():
    pairs=[(k,t) for k in OBJECTS for t in TIMES]
    pairs.remove(("cup","early"))
    return [dict(case(k,t,"A","recover"),model="park_watch",policy="park")
            for k,t in [("cup","early"),*pairs]]


if __name__=="__main__":
    c=all_cases()
    store("parkcup",dict(common={},cases=c[:1]))
    store("parkrest",dict(common={},cases=c[1:]))
