"""Preregister the first full paired endpoint benchmark, four draws per seed."""
from robot import home_domain as d
from scripts.challenges import store

START=810410
N=100


def settings():
    return dict(common=dict(model="home_scope",design="packed155",mode="M",
                            purpose="endpoint opportunity",protocol="G2a"),
                grid=dict(task=list(d.TASKS),cell=list(d.CELLS)),
                cases=[dict(seed=i) for i in range(START,START+N)])


if __name__=="__main__":
    store("homescope",settings())
