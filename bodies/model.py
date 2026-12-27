"""MuJoCo models of the bodies, made by editing the generated model of outboard155.

Every body keeps the same room, article, hand, jaw drive and part names, so ``fable.world.World``, the planner and
the scorer read it unchanged. Numbers come from data/bodies.json, where each one says whether it is published or a
guess. ``build(name, c, plan)`` has the signature of ``fable.hardware.build`` after the body name.

outboard155        returned by fable.hardware.build untouched
outboard155_flat   flat_forearm of fable/hardware.py, with the mass and inertia of the new parts
aharobot           boxes, axes, ranges and drives measured in the makers' files; no file of theirs, and none made from one, is here
xlerobot           primitives sized from XLeRobot's MuJoCo file (Apache-2.0, data/XLEROBOT_LICENSE); fixed height
"""
import contextlib
from dataclasses import replace
import json
from math import pi
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from fable import hardware, kin
from robot import cad_load, depth, home_motion, home_room, home_view
from robot.pendulum import M1

from . import serial
from .arms import Serial5, TwoLink

DATA = Path(__file__).resolve().parent / "data"
SPEC = json.loads((DATA / "bodies.json").read_text())["bodies"]
ORIGINAL, REFERENCE, Arm = hardware.build, kin.AXES, kin.Arm      # bodies.using replaces these names in fable
MOUNT = .040                # hand mount plane in the frame of the common hand, whose TCP is .155 m out
ALUMINIUM = 2700.


def number(body, key):
    return SPEC[body]["fields"][key]["value"]


def eyes(body):
    """[(module, name, function)] for a body with its head elsewhere: the common depth camera at that place, turned to the same
    point as on outboard155, whichever mount is asked for."""
    if "eye_m" not in SPEC[body]["fields"]:
        return []
    camera = depth.Camera(tuple(number(body, "eye_m")), home_view.calibration("right").look)

    def mount(view):
        if body == "xlerobot":                  # the head of its model is there already
            return ""
        return home_room.block("depth_unit", np.array(camera.eye) - .025 * camera.axes[2], (.054, .017, .017), home_room.DARK, mass=.116,
                               extra=f'xyaxes="{home_room.vec(camera.axes[:2].ravel())}"')
    return [(home_view, "calibration", lambda view: camera), (home_view, "mount", mount)]


@contextlib.contextmanager
def changed(body, values):
    """Other values for some fields of a descriptor, to see what hangs on a guess."""
    fields = SPEC[body]["fields"]
    old = {k: fields[k] for k in values}
    try:
        for k, value in values.items():
            fields[k] = dict(old[k], value=value)
        yield
    finally:
        fields.update(old)


def text(*values):
    return " ".join(f"{x:.8g}" for x in values)


def geom(doc, name):
    node = doc.find(f".//geom[@name='{name}']")
    if node is None:
        raise KeyError(name)
    return node


def put(node, **attributes):
    for key, value in attributes.items():
        node.set(key, value if isinstance(value, str) else text(*np.atleast_1d(value)))
    return node


def box(parent, name, low, high, mass, rgba=".67 .75 .8 1", **extra):
    low, high = np.asarray(low, dtype=float), np.asarray(high, dtype=float)
    return put(ET.SubElement(parent, "geom"), name=name, type="box", pos=.5 * (low + high), size=.5 * (high - low),
               mass=mass, rgba=rgba, **extra)


def weigh(doc):
    """Mass of the robot in the MJCF: explicit inertials first, geom masses otherwise."""
    total = 0.
    for body in doc.find(".//body[@name='base']").iter("body"):
        own = body.find("inertial")
        total += float(own.get("mass")) if own is not None else sum(float(g.get("mass", 0.)) for g in body.findall("geom"))
    return total


def casters(doc, d, radius, **extra):
    """Two casters as one bar across the back, which rests on the floor at its two ends."""
    put(geom(doc, "caster"), type="capsule", pos=(d.caster_x, 0., radius), quat=(.5 ** .5, .5 ** .5, 0., 0.), size=(radius, d.caster_half), **extra)


# --- flat forearm ------------------------------------------------------------
def beam(width, height, wall, length):
    """Mass (kg) and vertical-bending second moment (mm4) of a rectangular aluminium tube, sizes in mm, length in m."""
    inner = (width - 2 * wall, height - 2 * wall)
    area = width * height - inner[0] * inner[1]
    return ALUMINIUM * area * 1e-6 * length, (width * height ** 3 - inner[0] * inner[1] ** 3) / 12.


def flat(b, doc):
    """The collision shapes of the planned variant, plus the mass that goes with them.

    The .37 kg forearm of the reference is a 30 x 30 x 2 tube with its belt and fittings. Only the tube is replaced;
    the shorter riser loses mass in proportion. MuJoCo takes centre of mass and inertia from the moved shapes."""
    hardware.flat_forearm(doc)
    spec = number("outboard155_flat", "beam_mm")
    length = b.d.link
    extra = beam(*spec, length)[0] - beam(30, 30, 2, length)[0]
    for tag in "ab":
        fore, riser = geom(doc, tag + "fore"), geom(doc, tag + "riser")
        put(fore, mass=float(fore.get("mass")) + extra)
        top = float(riser.get("fromto").split()[-1])
        lost = float(riser.get("mass")) * (1. - top / .12)
        put(riser, mass=float(riser.get("mass")) - lost)
    b.d = replace(b.d, name="outboard155_flat", fore_kg=b.d.fore_kg + extra - lost, mass=b.d.mass + 2. * (extra - lost))
    return {}


# --- AhaRobot ----------------------------------------------------------------
def aha(b, doc):
    """Sizes measured in the makers' files (data/bodies.json names file and commit), as boxes, with the common wrist and hand.

    The arm lies in one plane, so the elbow only folds outward: the joint ranges of the right arm mirror those of the left."""
    f = lambda key: number("aharobot", key)
    L1, L2, half, x0, plane = f("upper_m"), f("fore_m"), f("shoulder_half_m"), f("shoulder_x_m"), f("arm_plane_m")
    low, high = f("lift_m")
    b.d = d = replace(b.d, name="aharobot", mass=f("mass_kg"), link=L1, shoulder=half, x0=x0, play=f("play_rad"), counter_kg=0.,
                      track=f("track_m"), wheel_radius=f("wheel_radius_m"), upper_kg=f("upper_kg"), fore_kg=f("fore_kg"),
                      lift_kg=f("carriage_kg"), zmin=low, velocity=(*f("speed"), *b.d.velocity[3:]),
                      peak=(f("lift_N"), f("joint_Nm"), f("joint_Nm"), *b.d.peak[3:]),
                      continuous=(f("lift_continuous_N"), f("continuous_Nm"), f("continuous_Nm"), *b.d.continuous[3:]),
                      stiffness=(*f("loop_kp"), *b.d.stiffness[3:]), kd=(*f("loop_kd"), *b.d.kd[3:]),
                      wheel_x=f("wheel_x_m"), caster_x=f("caster_x_m"), caster_half=f("caster_half_m"))
    shapes, motors = f("arm_shapes_m"), f("servos_per_joint")
    losses = dict(armature=motors * M1.inertia, frictionloss=motors * M1.friction, damping=motors * M1.viscous)
    start = {}

    def shape(node, name, side, turn=0.):
        """A box given for the left arm as low and high corner, z from the plane of the arm."""
        lo, hi = np.array(shapes[name], dtype=float).T
        y = sorted((side * lo[1], side * hi[1]))
        lo[1], hi[1] = y
        node.attrib.pop("fromto", None)
        put(node, type="box", pos=.5 * (lo + hi) + (0., 0., plane), size=.5 * (hi - lo), quat=(np.cos(.5 * side * turn), 0., 0., np.sin(.5 * side * turn)))
        return node

    for tag, side in zip("ab", (1, -1)):
        carriage = put(doc.find(f".//body[@name='{tag}carriage']"), pos=(x0, side * half, 0.))
        put(shape(geom(doc, tag + "block"), "carriage", side), mass=d.lift_kg)
        put(carriage.find("joint"), range=(low, high))
        upper = carriage.find(f"body[@name='{tag}upper']")
        ranges = [sorted(side * np.array(f(k))) for k in ("shoulder_range", "elbow_range")]
        put(upper.find("joint"), range=ranges[0], **losses)
        put(upper.find("body/joint"), range=ranges[1], **losses)
        kg = f("servo_module_kg")
        put(shape(geom(doc, tag + "upper"), "upper", side, f("upper_skew_rad")), mass=d.upper_kg - 2. * kg)
        for n, name in enumerate(("shoulder", "elbow")):
            put(shape(ET.SubElement(upper, "geom"), name, side), name=f"{tag}module{n}", mass=kg, rgba=".13 .16 .2 1")
        fore = put(upper.find("body"), pos=(L1, 0., 0.))
        put(fore.find("body"), pos=(L2, 0., 0.))
        # The common yaw drive (yawcase, beltcase, drop: 0.26 kg) sits on their forearm in the place of their yaw servo.
        own = d.fore_kg - sum(float(geom(doc, tag + k).get("mass")) for k in ("yawcase", "beltcase", "drop"))
        put(shape(geom(doc, tag + "fore"), "fore", side), mass=.5 * own)
        put(shape(geom(doc, tag + "riser"), "fore_bracket", side), mass=.5 * own)
        put(geom(doc, tag + "drop"), fromto=(L2, 0., .092, L2, 0., plane))
        put(geom(doc, tag + "beltcase"), pos=(.5 * (.102 + L2 + .023), 0., .146), size=(.5 * (L2 + .023 - .102), .023, .008))
        # No counterweight on a belt slide. The planning copy still expects its joint, so a massless follower stays.
        put(geom(doc, tag + "ballast"), mass=.001, contype="0", conaffinity="0")
        put(doc.find(f".//joint[@name='{tag}weight']"), range=(-1., 3.))
        name = {1: "left", -1: "right"}[side]
        lo, hi = np.array(f("rail_m")).T
        put(geom(doc, name + "mast"), pos=(.5 * (lo[0] + hi[0]), .5 * side * (lo[1] + hi[1]), .5 * (lo[2] + hi[2])), size=.5 * (hi - lo))
        r = d.wheel_radius
        put(doc.find(f".//body[@name='{name}']"), pos=(d.wheel_x, side * .5 * d.track, r))
        put(geom(doc, name + "tire"), size=r)
        for drive, slot in (("lift", 0), ("shoulder", 1), ("elbow", 2)):
            put(doc.find(f"actuator/position[@name='{tag}{drive}']"), kp=d.stiffness[slot], kv=d.kd[slot],
                forcerange=(-d.peak[slot], d.peak[slot]))
        arm = arm_of("aharobot", side, L1, half, x0, d.offset, *limits(doc, tag))
        q = arm.parts(home_motion.stowed()["ab".index(tag)], (0., 0., 0.), 1)[0]
        start.update({tag + a: float(v) for a, v in zip(REFERENCE, q)})
        start[tag + "weight"] = 1.44 - float(q[0])
    base = doc.find(".//body[@name='base']")
    lo, hi = np.array(f("rail_m")).T
    put(geom(doc, "cross_tie"), pos=(.5 * (lo[0] + hi[0]), 0., hi[2] - .01), size=(.5 * (hi[0] - lo[0]), lo[1], .01))
    for name, (lo, hi) in ((name, np.array(x).T) for name, x in f("base_shapes_m").items()):
        node = geom(doc, "box") if name == "box" else ET.SubElement(base, "geom")
        put(node, name=name, type="box", pos=.5 * (lo + hi), size=.5 * (hi - lo), rgba=".67 .75 .8 1")
    casters(doc, d, f("caster_radius_m"))
    # The shape of their base in mass and inertia, scaled to the published total. Where the unlisted 29 kg sit is not known.
    own = ET.SubElement(base, "inertial")
    put(own, mass=1., pos=f("base_com_m"), diaginertia=(1., 1., 1.))
    kg = d.mass - weigh(doc) + 1.
    put(own, mass=kg, diaginertia=np.array(f("base_inertia")) * kg / f("base_cad_kg"))
    return start


def limits(doc, tag):
    bounds = [list(map(float, doc.find(f".//joint[@name='{tag}{a}']").get("range").split())) for a in REFERENCE]
    return np.array(bounds).T


# --- XLeRobot ----------------------------------------------------------------
SLOTS = tuple(name for name, _, _ in SPEC["xlerobot"]["joints"])


def xle(b, doc):
    f = lambda key: number("xlerobot", key)
    shift = f("front_m") - f("cart_centre_m")[0] - .5 * f("cart_m")[0]     # their chassis frame to the bench frame
    x0, half, pan = f("pan_x_m") + shift, f("pan_half_m"), f("pan_z_m")
    height = pan + f("rise_m")
    L1, L2, step, roll_x = f("upper_m"), f("fore_m"), f("step_m"), f("roll_x_m")
    kg = f("link_kg")
    speed, torque, stall, drag = f("speed_no_load") * f("speed_use"), serial.TORQUE, f("stall_Nm"), f("stall_Nm") / f("speed_no_load")
    wheel_Nm = b.d.wheel_peak
    ranges = [(-1e-6, 1e-6), *(f(k) for k in ("pan_range", "shoulder_range", "elbow_range", "wrist_range", "roll_range"))]
    b.d = replace(b.d, name="xlerobot", mass=f("mass_kg"), link=L1, shoulder=half, x0=x0, offset=f("hand_m"), play=f("play_rad"),
                  counter_kg=0., track=f("track_m"), wheel_radius=f("wheel_radius_m"), zmin=0., velocity=(1., *[speed] * 5),
                  peak=(1000., *[torque] * 5), continuous=(1000., *[f("rated_Nm")] * 5), stiffness=(1e5, *[f("servo_kp")] * 5),
                  kd=(1e3, *[f("servo_kd")] * 5), upper_kg=kg["upper"], fore_kg=kg["fore"], lift_kg=kg["base"],
                  wheel_x=f("wheel_x_m"), caster_x=f("caster_x_m"), caster_half=f("caster_half_m"), wheel_peak=stall)
    b.sweep = False                             # the housing check describes the packaged forearm, which is absent
    base = doc.find(".//body[@name='base']")
    actuators, equalities = doc.find("actuator"), doc.find("equality")
    for node in list(actuators):
        if node.get("joint")[1:] in REFERENCE:
            actuators.remove(node)
    b.start = {k: v for k, v in b.start.items() if k[1:] not in REFERENCE}
    b.names, b.wrist_tuning = [], {}
    stow = np.array([0., 0., -2.75, 2.65, -1.35, 0.])       # folded over the cart, hand up
    start = {}
    paint = {"a": ".02 .58 .54 1", "b": ".09 .28 .43 1"}
    for tag, side in zip("ab", (1, -1)):
        hand = doc.find(f".//body[@name='{tag}wrist']")
        unhouse(doc, tag, 1e3 * f("adapter_kg"))
        if f("hand_kg") is not None:
            lighter(hand, f("hand_kg") / hand_mass(doc, tag))
        base.remove(base.find(f"body[@name='{tag}carriage']"))
        put(geom(doc, tag + "ballast"), mass=.001, contype="0", conaffinity="0")
        put(doc.find(f".//joint[@name='{tag}weight']"), range=(-1., 3.))
        still = next(e for e in equalities if e.get("joint1") == tag + "weight")
        still.attrib.pop("joint2")
        still.set("polycoef", "0 0 0 0 0")
        start[tag + "weight"] = 1.44

        def link(parent, name, pos, slot, axis, body_kg, low, high):
            body = put(ET.SubElement(parent, "body"), name=tag + name, pos=pos)
            put(ET.SubElement(body, "joint"), name=tag + SLOTS[slot], type="hinge" if slot else "slide", axis=axis,
                range=ranges[slot], **(serial.LOSSES if slot else dict(armature=1.)))
            box(body, tag + name, low, high, body_kg, paint[tag])
            return body

        def brake(body, n, pos):
            """The coil that holds one of the three joints open: weight on the part before that joint, no shape to touch."""
            put(ET.SubElement(body, "geom"), name=f"{tag}brake{n}", type="sphere", pos=pos, size=.0125, mass=f("arm_brake_kg"), contype="0", conaffinity="0")

        mount = link(base, "block", (x0, side * half, 0.), 0, "0 0 1", .02, (-.02, -.026, pan - .0315), (.05, .026, pan - .0005))
        turn = link(mount, "column", (0., 0., 0.), 1, "0 0 1", kg["base"], (-.012, -.026, pan + .0365), (.051, .026, pan + .1125))
        upper = link(turn, "upper", (step, 0., height), 2, "0 1 0", kg["upper"], (-.012, -.030, -.020), (L1 + .018, .030, .020))
        fore = link(upper, "fore", (L1, 0., 0.), 3, "0 1 0", kg["fore"], (-.012, -.030, -.018), (L2 + .010, .030, .018))
        wrist = link(fore, "turret", (L2, 0., 0.), 4, "0 1 0", kg["wrist"], (-.012, -.030, -.016), (roll_x - .002, .030, .016))
        ET.SubElement(wrist, "site", name=tag + "cut", size=".003")
        for n, (body, pos) in enumerate(((turn, (step, 0., height)), (upper, (L1, 0., 0.)), (fore, (L2, 0., 0.)))):
            brake(body, n, pos)
        put(hand, pos=(roll_x - MOUNT, 0., 0.))
        put(hand.find("joint"), name=tag + SLOTS[5], range=ranges[5], **serial.LOSSES)
        wrist.append(hand)
        for slot, name in enumerate(SLOTS):
            gains = b.d.stiffness[slot], b.d.kd[slot]
            node = ET.SubElement(actuators, "general" if slot > 2 else "position", name=tag + name, joint=tag + name)
            if slot > 2:                        # the three distal joints get the voltage drive of the reference wrist
                serial.voltage(node)
                b.wrist_tuning[tag + name] = gains
            else:
                put(node, kp=gains[0], kv=gains[1], forcerange=(-b.d.peak[slot], b.d.peak[slot]))
            b.names.append(tag + name)
        start.update({tag + name: float(v) for name, v in zip(SLOTS, stow)})
        name = {1: "left", -1: "right"}[side]
        base.remove(geom(doc, name + "mast"))
        put(doc.find(f".//body[@name='{name}']"), pos=(b.d.wheel_x, side * .5 * b.d.track, b.d.wheel_radius))
        put(geom(doc, name + "tire"), size=b.d.wheel_radius, mass=.3)
        # One servo per wheel. Its torque falls in a line from stall to nothing at the no-load speed: the drive is cut off at stall
        # and the back-EMF is a damping of the joint. Below that line the speed loop is the common one, torque = kv * (goal - speed).
        drive, axle = doc.find(f"actuator/velocity[@name='{name}']"), doc.find(f".//joint[@name='{name}']")
        kv, made = float(drive.attrib.pop("kv")), float(drive.get("forcerange").split()[1]) / wheel_Nm      # made: this copy's motor strength
        drive.tag = "general"
        put(drive, gainprm=kv, biastype="affine", biasprm=(0., 0., drag - kv), forcelimited="true", forcerange=(-made * stall, made * stall))
        put(axle, damping=float(axle.get("damping")) + drag)
    base.remove(geom(doc, "cross_tie"))
    size, centre = np.array(f("cart_m")), np.array(f("cart_centre_m")) + (shift, 0., 0.)
    put(geom(doc, "box"), pos=centre, size=.5 * size)
    head = f("head_x_m") + shift
    box(base, "post", (head - .015, -.015, centre[2] + .5 * size[2]), (head + .015, .015, f("head_top_m") - .05), .3)
    box(base, "camera", (head - .02, -.05, f("head_top_m") - .05), (head + .07, .05, f("head_top_m")), .3)
    casters(doc, b.d, f("caster_radius_m"), mass=.2)
    # Their mass with their own jaws; the common hand and the arm brakes, which every body has to have, come on top.
    ours = 2. * hand_mass(doc) + 6. * f("arm_brake_kg")
    put(geom(doc, "box"), mass=float(geom(doc, "box").get("mass")) + f("mass_kg") - 2. * f("stock_hand_kg") + ours - weigh(doc))
    return start


def unhouse(doc, tag, grams):
    """Take the wrist housing with its two roll motors off the hand and bolt the jaws on with a small adapter.
    On this body the roll motor sits in the arm, so that housing is a part of the other bodies, not of the hand."""
    wrist, palm = doc.find(f".//body[@name='{tag}wrist']"), geom(doc, tag + "palm")
    own = wrist.find("inertial")
    read = lambda key, scale: scale * np.array([float(x) for x in own.get(key).split()])
    xx, yy, zz, xy, xz, yz = read("fullinertia", 1e9)
    from hardware.hand import mjcf
    housing = mjcf.housing(doc, tag) or cad_load.stationary("guard", float(palm.get("mass")) / .365)[0]
    parts = [(1e3 * float(own.get("mass")), read("pos", 1e3), np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]))]
    parts += [(-g, x, -j) for g, x, j in housing] + [cad_load.box(grams, [64., 0., 0.], [24., 25., 20.])]
    wrist.remove(own)
    cad_load.inertia(wrist, cad_load.combine(parts))
    put(palm, size=(.024, .025, .020))


def lighter(hand, share):
    """The same hand with ``share`` of the mass and inertia in every part."""
    for node in hand.iter():
        for key in ("mass", "fullinertia", "diaginertia") if node.tag == "inertial" else ("mass",) if node.tag == "geom" else ():
            if node.get(key):
                put(node, **{key: share * np.array([float(x) for x in node.get(key).split()])})


def hand_mass(doc, tag="a"):
    """Everything that turns with the roll joint."""
    total = 0.
    for body in doc.find(f".//body[@name='{tag}wrist']").iter("body"):
        own = body.find("inertial")
        total += float(own.get("mass")) if own is not None else sum(float(g.get("mass", 0.)) for g in body.findall("geom"))
    return total


# --- entry points ------------------------------------------------------------
BUILDS = dict(flat=flat, aha=aha, xle=xle)


def arm_of(name, *reference):
    """One arm of a body. ``reference`` are the arguments of ``fable.kin.Arm``."""
    f = lambda key: number(name, key)
    if name == "aharobot":
        return TwoLink(*reference, f("fore_m"))
    if name == "xlerobot":
        return Serial5(*reference, f("fore_m"), f("pan_z_m") + f("rise_m"), f("step_m"))
    return Arm(*reference)


def build(name, c, plan):
    """``fable.hardware.build`` for any body: (Build, MjModel, MjData, xml, plan). A hand given as ``variant`` stays on."""
    rule = SPEC[name]["build"]
    if rule is None:
        return ORIGINAL(c, plan)
    if hardware.flat_forearm in hardware.VARIANTS.get(c.get("variant"), ()):
        raise ValueError(f"{c['variant']} changes the forearm, which is the business of the body: name a hand only")
    with serial.reference_gears():
        b, _, _, xml, plan = ORIGINAL(dict(c, design="outboard155"), plan)
    doc = ET.fromstring(xml)
    start = BUILDS[rule](b, doc)
    b.start.update(start)
    xml = ET.tostring(doc, encoding="unicode")
    m = mj.MjModel.from_xml_string(xml)
    v = mj.MjData(m)
    for joint, q in b.start.items():
        v.joint(joint).qpos[0] = q
        if joint in b.names and not (b.wrist_clock and joint in b.wrist_tuning):
            v.actuator(joint).ctrl[0] = q
    mj.mj_forward(m, v)
    if rule == "xle":
        serial.remember(m, b.names)
    return b, m, v, xml, plan
