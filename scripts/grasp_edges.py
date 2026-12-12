"""Unprepared edge control, sensitivity and contact footage."""
from robot.ledger import records
from robot.run import exact_case
from scripts.grasp_trials import base,save,CONFIGURATIONS


def compare():
    edge=dict(center=[-.119,0.])
    variants=[dict(center=[.0031,.0042]),dict(friction=.15),dict(mesh=[49,37]),
              dict(dt=1/2400,iterations=24),dict(slack=.005,seed=718),dict(edge,preload=3.4)]
    return [dict(edge,gripper=k) for k in CONFIGURATIONS]+[
        dict(mod,gripper=k) for mod in variants for k in ("pinch","toe","roller","sweep")]


def focus():
    rows={r["case"]:r for r in records(batch="pinchgrid") if r["outcome"] in ("pass","fail")}
    return [dict(exact_case(rows[i]),repeat_of=rows[i]["id"]) for i in (0,2,4,5)]


if __name__=="__main__":
    save("pinchfilm",{},focus())
    save("pinchedge",base(),compare())
