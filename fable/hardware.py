"""Hardware variants of the integrated robot, expressed as edits of the generated model.

The reference machine is built by the inherited code and is never touched:
``build(c, plan)`` without a variant returns exactly ``robot.home_room.build``.
A variant rewrites named geoms of the generated MJCF (sizes and positions only;
kinematics, joints, actuators, masses and the scorer stay the same), so a
hardware change can be compared with the reference under the same controller,
dynamics and gates. The scored forearm-to-hand housing gap is computed by the
inherited code from the compiled geometry, so it follows the edit.

Variants are design hypotheses for simulation. Nothing here has been built.
"""
from xml.etree import ElementTree as ET

import mujoco as mj

from robot import home_room


def _vec(values):
    return " ".join(f"{x:.6g}" for x in values)


def _geom(doc, name):
    node = doc.find(f".//geom[@name='{name}']")
    if node is None:
        raise KeyError(name)
    return node


def flat_forearm(doc, top=.106, thick=.024, half_width=.030):
    """Forearm as a flat box beam just above the wrist yoke, belt inside, remote yaw servo
    through the beam near the elbow. The reference has a 46 mm tube at 120 mm with a belt
    case on top (154 mm) and a servo case to 158 mm above the hand axis."""
    mid = top - .5 * thick
    for tag in "ab":
        fore = _geom(doc, tag + "fore")
        x0, _, _, x1, _, _ = map(float, fore.get("fromto").split())
        fore.attrib.pop("fromto")
        fore.set("type", "box")
        fore.set("pos", _vec((.5 * (x0 + x1), 0., mid)))
        fore.set("size", _vec((.5 * (x1 - x0), half_width, .5 * thick)))
        riser = _geom(doc, tag + "riser")
        riser.set("fromto", _vec((0., 0., 0., 0., 0., mid)))
        drop = _geom(doc, tag + "drop")
        x = float(drop.get("fromto").split()[0])
        drop.set("fromto", _vec((x, 0., top - thick + .004, x, 0., mid)))
        drop.set("size", ".010")
        belt = _geom(doc, tag + "beltcase")
        px, py, _ = map(float, belt.get("pos").split())
        sx, sy, _ = map(float, belt.get("size").split())
        belt.set("pos", _vec((px, py, mid)))
        belt.set("size", _vec((sx, min(sy, half_width - .004), .5 * thick - .003)))
        # Remote yaw servo pair behind the elbow axis, straddling the beam, where it stays
        # outside shelves and wall-unit overhangs. Same case size as the reference.
        case = _geom(doc, tag + "yawcase")
        sx, sy, sz = map(float, case.get("size").split())
        case.set("pos", _vec((-.010 - sx, 0., top + .017 - sz)))


def slim_hand(doc, pad=.024, half_width=.066, carrier=.068, tags="ab"):
    """Pads 48 mm instead of 104 mm across, palm 132 mm instead of 160 mm wide, and the jaw
    carrier 136 mm instead of 164 mm: the 104 mm stroke plus the two 16 mm pads, with no drive
    overhang beside the jaws (the reference keeps 14 mm of rack and drum on each side)."""
    for tag in tags:
        for side in "lr":
            node = _geom(doc, tag + side + "pad")
            sx, sy, _ = map(float, node.get("size").split())
            node.set("size", _vec((sx, sy, pad)))
            for part in ("strip", "nose"):
                node = doc.find(f".//geom[@name='{tag + side + part}']")
                if node is None:
                    continue
                size = list(map(float, node.get("size").split()))
                size[-1] = min(size[-1], pad)
                node.set("size", _vec(size))
        for part in ("palm", "carrier", "guide"):
            node = doc.find(f".//geom[@name='{tag + part}']")
            if node is None:
                continue
            sx, _, sz = map(float, node.get("size").split())
            node.set("size", _vec((sx, half_width if part == "palm" else carrier, sz)))


VARIANTS = {
    "flatfore": (flat_forearm,),
    "slimhand": (slim_hand,),
    "flatslim": (flat_forearm, slim_hand),
    # Complementary hands: arm a slim for clutter, arm b keeps the broad tool face.
    "flatmixed": (flat_forearm, lambda doc: slim_hand(doc, tags="a")),
}


def build(c, plan):
    """``robot.home_room.build`` for the reference machine or for ``c['variant']``."""
    name = c.get("variant")
    if not name:
        return home_room.build(c, plan)
    d = c["room"]
    b = home_room.mobile(c, plan)
    if c.get("sponge_k"):
        d = dict(d, sponge_k=c["sponge_k"])
    b.bodies.extend((home_room.room(d), home_room.furnishing(d), home_room.article(d)))
    # The inherited ``create`` rewrites parts of the XML before it compiles (CAD guard volume
    # of the jaw carrier, audited inertias, tolerances), so an edit of ``b.xml()`` can be
    # overwritten: until 2026-12-14 the carrier of the slim hand silently kept its 164 mm.
    # Edit the XML that is really compiled, then compile and initialise as the tail of
    # ``robot.machine`` ``create`` does.
    _, _, xml = b.create()
    doc = ET.fromstring(xml)
    for edit in VARIANTS[name]:
        edit(doc)
    xml = ET.tostring(doc, encoding="unicode")
    m = mj.MjModel.from_xml_string(xml)
    v = mj.MjData(m)
    for joint, q in b.start.items():
        v.joint(joint).qpos[0] = q
        if joint in b.names and not (b.wrist_clock and joint in b.wrist_tuning):
            v.actuator(joint).ctrl[0] = q
    mj.mj_forward(m, v)
    return b, m, v, xml, plan
