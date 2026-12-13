"""Household transfer cases. Seed bands do not overlap the endpoint test."""
from robot import home_domain as d
from scripts.challenges import store


def settings(tasks,cells,start,n,modes=("M",),compact=True):
    return dict(common=dict(model="home_transfer",design="packed155",repark=True,compact=compact),
                grid=dict(mode=list(modes),task=list(tasks),cell=list(cells)),
                cases=[dict(seed=s) for s in range(start,start+n)])


def both(c):
    c["common"].pop("design")
    c["common"]["swing"]=True
    c["grid"]={"design":["packed155","outboard155"],**c["grid"]}
    return c


if __name__=="__main__":
    store("neutralpose",settings(d.layout.FULL,("nominal",),71203,1,("M","E"),False))
    store("openswing",both(settings(d.layout.FULL,("nominal",),71203,1,("M","E"))))
    store("roompilot",both(settings(d.layout.FULL,d.CELLS,610420,1)))
