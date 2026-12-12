"""Retain motor sample time even when the integrator goes to 8 kHz."""
from scripts.rim_rate import cases,store


def refined():
    ref=list(cases())
    light=list(cases(True))
    return [dict(c,dt=h) for h in (.000125,.00025)
            for c in [*ref[:2],*ref[4:6],light[0],ref[3]] if h!=.00025 or c not in ref[:2]]


if __name__=="__main__":
    store("rimstep",dict(common={},cases=refined()))
