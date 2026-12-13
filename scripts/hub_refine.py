"""F39b. Transfer only nominal passes, retaining every prior in the comparison."""
from scripts.challenges import store
from scripts.cloth_report import groups
from robot.hub_calibration import ERRORS


def cases(g):
    return [dict(r["initial"],model="hub_calibration",control=r["case"])
            for r in g["hubcell"] if not r["events"]]


def choose(rows):
    def key(r):
        m=r["metrics"]
        high=max(e for e,d in zip(ERRORS,m["bounds"],strict=True) if d["passed"]==m["corners"])
        return -high,-m["smallest_um"],m["outer_mm"],m["extension_mm"]
    return min([r for r in rows if not r["events"]],key=key,default=None)


if __name__=="__main__":
    rows=cases(groups("hubcell"))
    assert len(rows)==8
    store("hubcal",dict(common={},cases=rows))
