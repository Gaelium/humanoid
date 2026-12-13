"""F42b. Change only the final transfer position after a two-hand edge pickup."""
from robot.fold_path import check
from scripts import gather_trials
from scripts.grasp_trials import save

CUTS=(0,16,32,48)


def cases():
    rows=list(gather_trials.edges())
    for cut in CUTS:
        for i,c in enumerate(rows[13:15]):
            a=c["series"]
            assert a["plant"]==("m1","m6")[i] and a["spring"]=="early" and a["speed"]==.018
            assert c["exit_offset"]==-.012 and c["release_shift"]==-.018
            yield dict(c,exit_offset=-(cut+12)/1000.)


if __name__=="__main__":
    rows=list(cases())
    for c in rows[::2]:
        m=check(c)
        print(c["exit_offset"],m["feasible"],m["reach_mm"],max(m["speed_ratios"]))
        if not m["feasible"]:
            raise ValueError("Placement outside reference limits")
    save("edgeplace",{},rows)
