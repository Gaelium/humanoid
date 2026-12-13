"""F35h. Keep the same dropped material under the two powered hands."""
from scripts import settle_trials,wide_cloth
from scripts.grasp_trials import save
from scripts.inspect_grips import copies,entries
from scripts.cloth_report import groups
from robot import spread
from robot.package import slide_mass
from robot.machine import DESIGNS


def inputs():
    prior=list(settle_trials.cases())
    assert [c["gripper"] for c in prior]==["round","round","fixed","fixed"]*2
    for i in (3,2,7,6):
        c=dict(prior[i])
        assert c.pop("reflected_kg")==.04
        d=dict(c,design="packed155",mass=slide_mass(DESIGNS["packed155"]),
               jaw_wire="three",jaw_tags="ab",check_gears="three",
               series=dict(plant="m1",speed=.015,opening=.021,force=31.5,spring="early"),
               wait_case=i,observe_wait=True)
        yield from wide_cloth.endpoints(d)


def tests(rows):
    assert [r["initial"] for r in rows]==list(settle_trials.cases())
    return [i for i in range(4) if all(r["outcome"]=="pass" and r["metrics"]["persistent_rest"]
                                      for r in rows[i::4])]


if __name__=="__main__":
    assert tests(groups("spreadwait")["spreadwait"])==[3]
    a=list(inputs())
    for c in a[::2]:
        d=spread.check(c)
        print(c["wait_case"],d["feasible"],d["reach_mm"],max(d["speed_ratios"]))
        if not d["feasible"]:
            raise ValueError("Resolve the command first")
    save("drumload",{},a)
    z=entries("spreadwait")
    save("waitfilm",{},copies([z[i] for i in (2,3,7)]))
