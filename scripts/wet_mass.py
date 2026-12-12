"""F17f estimated slider tolerances, centered on the lighter hardware."""
from random import Random

from scripts.challenges import store,wash


def fresh():
    base=wash(39000,100)
    base["common"]["brush_record"]=True
    for row in base["cases"]:
        row.update(slider_scale=round(Random(row["seed"]+803271).uniform(.414,.506),7))
    return base


if __name__=="__main__":
    store("washmass",fresh())
