"""F36u. Matched static pressure reference, no dynamics or textile qualification."""
from itertools import product
import numpy as np

from robot.flat_pressure import TARGETS,WIDTHS,YAW,RULES
from scripts.challenges import store


def cases():
    for (rule,order),pitch,diagonal,w,force,yaw in product(
            RULES,(10,5),("alternate","shifted"),WIDTHS,TARGETS,YAW):
        yield dict(model="flat_pressure",task="pressure",design="packed155",seed=0,mode="M",
                   rule=rule,order=order,pitch_mm=pitch,diagonal=diagonal,span_mm=round(w*1000),
                   load_N=force,angle=yaw)


def ranking(items):
    score=max(m["peak"] for m in items)
    cost=items[0]["sites_per_cell"]
    rms=np.mean([m["rms"]**2 for m in items])
    return (0,cost,score,rms) if not any(m["failed"] for m in items) else (1,score,rms,cost)


if __name__=="__main__":
    store("flatrule",dict(common={},cases=list(cases())))
