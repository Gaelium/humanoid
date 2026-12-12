"""Selection using held-out optical medians and corresponding development faults."""
import sys
from scripts.challenges import store
from scripts.floor_report import data
from robot.run import exact_case


def select(name,measure):
    cases=[r for r in data(name) if r["mode"]=="A"]
    assert len(cases)==100
    ok=[r for r in cases if r["outcome"]=="pass"]
    return sorted(ok,key=lambda r:(measure(r["metrics"]),r["case"]))[(len(ok)-1)//2]


def kitchen():
    return [data("padslow")[20],data("padslow")[25],select("padcheck",lambda m:m["area"]),
            *[select(name,lambda m:m["slip_mm"]) for name in ("loadcheck","unloadcheck")]]


def basin():
    return [data("washfault")[3],select("washcheck",lambda m:min(m["wash"]))]


if __name__=="__main__":
    name=sys.argv[1]
    rows={"kitchenfilm":kitchen,"basinfilm":basin}[name]()
    print([r["id"] for r in rows])
    store(name,dict(common={},cases=[dict(exact_case(r),source_id=r["id"]) for r in rows]))
