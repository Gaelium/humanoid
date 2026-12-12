"""Fresh tray poses after the separate bar and brush movements."""
from random import Random
from scripts.challenges import wash,store
from scripts.rinse_space import CHANGED


def inputs():
    s=wash(42000,100)
    s["common"].update(CHANGED,brush_record=True)
    for row in s["cases"]:
        row["slider_scale"]=round(Random(row["seed"]+803271).uniform(.414,.506),7)
    return s


if __name__=="__main__":
    store("rimgate",inputs())
