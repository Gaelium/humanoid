"""Freeze matched sink trials after isolating the simulated flow annotation."""
from scripts.challenges import store,wash
from scripts.kitchenfilm import basin
from robot.run import exact_case


if __name__=="__main__":
    cfg=dict(common={},cases=[dict(exact_case(r),initial_source=r["id"]) for r in basin()])
    store("basinplain",cfg)
    store("basinredo",cfg)
    store("washview",wash(38000,100))
