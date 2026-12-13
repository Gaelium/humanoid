"""G4. Separate the return offset, planning and the effect of shifted rooms."""
from robot import home_domain as d
from scripts.challenges import store
from scripts.transfer_trials import settings


def scenes(nominal=False):
    cfg=(settings(d.layout.FULL,("nominal",),71203,1,("M","E")) if nominal else
         settings(d.layout.FULL,d.CELLS,610420,1))
    cfg["common"].update(design="outboard155",low_return=True,swing=True,summary=True)
    cfg["grid"]={"routes":[True] if nominal else [False,True],**cfg["grid"]}
    return cfg


if __name__=="__main__":
    store("stowroute",scenes(True))
    store("roomroute",scenes())
