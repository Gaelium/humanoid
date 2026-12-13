"""F42a. Full factorial with the M1 and M6 36 mm straight-path starts."""
from itertools import product

from robot import crease_release
from scripts import center_fold
from scripts.grasp_trials import save


def cases():
    base=list(center_fold.cases())[1:3]
    for end,low,follow in product((108,120),(14,4),(0,1)):
        for i,c in enumerate(base):
            assert c["series"]["plant"]==("m1","m6")[i]
            yield dict(c,model="crease_release",laydown=[end,low,follow])


if __name__=="__main__":
    rows=list(cases())
    assert len(rows)==16
    for c in rows[::2]:
        test=crease_release.check(c)
        print(c["laydown"],test["feasible"],test["reach_mm"],max(test["speed_ratios"]),test["down_m_s"])
    save("creaseopen",{},rows)
