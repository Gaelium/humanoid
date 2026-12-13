"""Household transfer cases. Seed bands do not overlap the endpoint test."""
from robot import home_domain as d
from scripts.challenges import store


def settings(tasks,cells,start,n,modes=("M",),compact=True):
    return dict(common=dict(model="home_transfer",design="packed155",repark=True,compact=compact),
                grid=dict(mode=list(modes),task=list(tasks),cell=list(cells)),
                cases=[dict(seed=s) for s in range(start,start+n)])


if __name__=="__main__":
    store("neutralpose",settings(d.layout.FULL,("nominal",),71203,1,("M","E"),False))
