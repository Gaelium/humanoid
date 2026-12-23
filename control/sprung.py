"""Hand variant "sprung": every fingertip gives vertically, as a model edit like those of fable.hardware.

The simulated robot has this hand, and planner and controller are told so: both build the believed room with it. It therefore
stands here and not in plant/, which a controller may not import. A run asks for it with hand "sprung" (bodies/__init__.py).

Pad, strip and nose of each finger move into a child body that slides back along the approach axis against a
spring. Their geom names, the total mass and the inertia about the resting pose stay the same. The idea comes from
the wedge blades of bimanual-fold (hardware/gripper/cad/params.py and sim_checks.py press_model at 485dcd9, MIT
licence, copyright 2026 the bimanual-fold authors); no code was copied. Package 5 builds the real part: STIFFNESS
and TRAVEL below are the only place where the two numbers stand.
"""
from math import sqrt
from xml.etree import ElementTree as ET

from fable import hardware
from robot import cad_load, seat_flex, shield
from robot.shoe_joint import unpack

STIFFNESS = 1400.               # N/m per finger, two fingers per hand
TRAVEL = .003                   # m from the outer stop, where the tip rests, to the inner stop
MOVING = .7                     # share of the 65 g finger shoe that moves (the largest that leaves a valid carrier is .8)
SHAPES = ("pad", "strip", "nose")


def sprung_tips(doc, stiffness=STIFFNESS, travel=TRAVEL):
    for tag in "ab":
        for side, key in enumerate("lr"):
            finger = doc.find(f".//body[@name='{tag}{key}finger']")
            whole = unpack(finger)
            g, x, j = seat_flex.shoe_metric(side)
            g, x, j = tip = MOVING * g, x, MOVING * j
            shield.change(finger, [whole, (-g, x, -j)])
            damping = 4. * sqrt(stiffness * g * 1e-3)       # twice critical, as in press_model
            child = ET.SubElement(finger, "body", name=f"{tag}{key}tip")
            cad_load.inertia(child, tip)
            ET.SubElement(child, "joint", name=f"{tag}{key}give", type="slide", axis="1 0 0", limited="true",
                          range=f"{-travel} 0", stiffness=str(stiffness), damping=f"{damping:.4f}", armature="0",
                          frictionloss="0", solreflimit=".002 1")
            for shape in SHAPES:
                geom = finger.find(f"geom[@name='{tag}{key}{shape}']")
                finger.remove(geom)
                child.append(geom)


def install():
    """Register "sprung" and "NAME+sprung" for every other variant. Safe to call again."""
    hardware.VARIANTS.setdefault("sprung", (sprung_tips,))
    for name, edits in list(hardware.VARIANTS.items()):
        if "sprung" not in name:
            hardware.VARIANTS.setdefault(name + "+sprung", (*edits, sprung_tips))
    return "sprung"
