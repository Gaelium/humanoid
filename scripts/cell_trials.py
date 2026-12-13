"""F39h. Keep all five geometric passes and their calibration errors."""
from scripts.spring_variants import cases as hardware,order
from scripts.challenges import store
from scripts.cloth_report import groups
from robot.cell_scale import SCHEDULES

PICKS=(9,13,14,16,17)


def cases():
    items=hardware()
    return [dict(items[i],model="cell_scale",parent_case=i,schedule=k)
            for i in PICKS for k in SCHEDULES]


def pick(rows):
    def score(r):
        d=r["metrics"]["ramp"]
        return (*order(r),d["max_N"],len(d["knots"]))
    return min((r for r in rows if not r["events"] and r["initial"]["profile"]!="middle"),
               key=score,default=None)


if __name__=="__main__":
    assert tuple(r["case"] for r in groups("earlyfit")["earlyfit"]
                 if r["metrics"]["good_hardware"]==128)==PICKS
    store("cellscale",dict(common={},cases=cases()))
