"""F38m. Preserve the measured 25 ms delay. Add only opening slew."""
from scripts.release_return import sticks
from scripts.challenges import store


def cases():
    for i,c in enumerate(sticks()):
        if i%24<12:
            continue
        d=c["series"]
        speed={"early":.024,"middle":.027}[d["spring"]]
        assert abs(d["opening"]+.003-speed)<1.e-12
        yield dict(c,series=dict(d,opening=speed))


if __name__=="__main__":
    store("pressmargin",dict(common={},cases=list(cases())))
