"""F36i. Transfer the two-position bite to loose drops, a fold and two stacks."""
from scripts.fold_step import reference
from scripts.cloth_shaft import shaft
from scripts.grasp_trials import save
from robot.package import slide_mass
from robot.machine import DESIGNS

PICKS=(1,3,5,15,17)
DRIVES=("direct","m1","m6")


def make(i,width,plant):
    c=reference("depthcloth",i)
    reflected=c.pop("reflected_kg")
    assert c["gripper"]=="stepped" and c["cutback"]==.014 and reflected==.04
    assert c["axial_damping"]==88. and c["release_gap"]==.048 and c["speed_gate"]
    if plant not in DRIVES:
        raise ValueError("Unregistered actuator")
    drive=shaft(plant) if plant!="direct" else dict(reflected_kg=.04)
    return dict(c,**drive,mass=slide_mass(DESIGNS["packed155"]),design="packed155",
                opening=width,face_mu=.78,accumulation="fixed",matched_case=i,
                face_trace=True,trace_digest=True,check_gears="three")


def cases():
    for i in PICKS:
        for width in (.036,.022):
            for plant in DRIVES:
                yield make(i,width,plant)


if __name__=="__main__":
    save("twohands",{},list(cases()))
