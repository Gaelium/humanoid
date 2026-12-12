"""Repeat every geometrically eligible projection. Keep the preferred one distinct."""
from scripts.cloth_report import groups
from scripts.whole_arm import matrix,store
from scripts.shoulder_trials import DEPTHS,trials


def select():
    g=groups("tipreach")["tipreach"]
    assert len(g)==28 and [r["initial"] for r in g]==trials()
    options=[]
    for i,d in enumerate(DEPTHS):
        a=g[7*i:7*i+7]
        if all(not r["events"] for r in a):
            options.append((max(r["metrics"]["slip_mm"] for r in a),-d))
    return [-x for _,x in sorted(options)]


if __name__=="__main__":
    assert select()==[.010,.014]
    for name,d in zip(("packten","packfourteen"),select()):
        store(name,matrix(d))
