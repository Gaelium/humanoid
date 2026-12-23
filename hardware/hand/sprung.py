"""Hand "sprung": the hand of the present robot (body outboard155, 104 mm wide) with the toe of the printed hand. Only the toe gives.

A model edit like those of fable.hardware. The simulated robot has this hand, and planner and controller are told so: both build the believed
room with it. control/sprung.py only imports the names below, and bodies/__init__.py gives the hand to a run that asks for "sprung".

The heel (geom pad) stays on the finger and ends at 163.5 mm. The toe, strip and nose, starts at 167 mm as the printed cap does, 3 mm further
back than the strip of the rigid hand, and slides back against a spring. Places, rate, travel and mass are those of the printed part
(params.py and the manifest). Geom names, the tip at 184 mm and the total mass stay the same.

Friction in the toe's guide: squeezed with N newtons, the toe resists sliding with lock_share * N (about two thirds, estimated). mjcf.Lock sets
it every 5 ms on every simulated robot made inside onrobot.installed(); bodies.using enters that for this hand. Outside it the toe slides freely,
which is kinder than the real part. An empty hand touches with a free toe in both cases. A closed one hardly gives.
"""
from math import sqrt
from xml.etree import ElementTree as ET

from fable import hardware
from robot import cad_load, shield
from robot.machine import vec
from robot.shoe_joint import unpack

from . import mjcf, params

STIFFNESS = 1000. * params.K_TIP        # N/m per finger, two fingers per hand: 1,400
TRAVEL = 1e-3 * params.GIVE             # m from rest to the inner stop: .003. Outward the toe has another params.OUT, .4 mm
HEEL = 1e-3 * params.HEEL_END           # m, front end of the part that stays
TOE = 1e-3 * params.CAP                 # m, where the moving part starts
SHAPES = ("strip", "nose")


def reach(geom, back=None, front=None):
    """Move the back or the front face of a box along the approach axis, metres."""
    at, half = (list(map(float, geom.get(k).split())) for k in ("pos", "size"))
    a, b = at[0] - half[0] if back is None else back, at[0] + half[0] if front is None else front
    if a >= b or geom.get("quat") or geom.get("euler"):
        raise ValueError(f"{geom.get('name')} is not a level box around {a} to {b}")
    geom.set("pos", vec([.5 * (a + b), *at[1:]]))
    geom.set("size", vec([.5 * (b - a), *half[1:]]))


def sprung_tips(doc, stiffness=STIFFNESS, travel=TRAVEL):
    for tag in "ab":
        for key in "lr":
            finger = doc.find(f".//body[@name='{tag}{key}finger']")
            part = lambda name: finger.find(f"geom[@name='{tag}{key}{name}']")
            g, x, j = tip = mjcf.body("broad", key + "tip")
            shield.change(finger, [unpack(finger), (-g, x, -j)])
            reach(part("pad"), front=HEEL)
            reach(part("strip"), back=TOE)
            child = ET.SubElement(finger, "body", name=f"{tag}{key}tip")
            cad_load.inertia(child, tip)
            ET.SubElement(child, "joint", name=f"{tag}{key}give", type="slide", axis="1 0 0", limited="true",
                          range=f"{-travel} {1e-3 * params.OUT}", stiffness=str(stiffness), damping=f"{.3 * sqrt(stiffness * g * 1e-3):.4f}",
                          armature="0", frictionloss="0", solreflimit=".002 1", solreffriction=".002 1", user=f"{params.lock_share():.10g}")
            for shape in SHAPES:
                geom = part(shape)
                finger.remove(geom)
                child.append(geom)


def install():
    """Register "sprung" and "NAME+sprung" for every other variant. Safe to call again. The hands of this folder have their own toes."""
    hardware.VARIANTS.setdefault("sprung", (sprung_tips,))
    for name, edits in list(hardware.VARIANTS.items()):
        if "sprung" not in name and not name.startswith("hand_"):
            hardware.VARIANTS.setdefault(name + "+sprung", (*edits, sprung_tips))
    return "sprung"
