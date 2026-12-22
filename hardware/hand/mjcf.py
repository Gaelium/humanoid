"""The MuJoCo hand, from params.py for shape and manifest.json for mass. Runs in the simulator's Python.

  edit(doc, "slim", "a")   put a hand on an arm of the G7 robot (an edit for fable.hardware.VARIANTS)
  with installed(): ...    the variants below by name, for fable.g7, rig and score
  bench(tag, ...)          one free-standing hand on three driven slides, for grip.py

Geom names stay: pad, strip, nose, stem on each finger, carrier (guide on the arm with the floating jaw centre)
and palm. The planner reads the pad width from them. With the toe spring, strip and nose sit on a child body
<finger>tip with one slide <finger>give along the reach axis: 0 at rest, -3 mm pushed in.

pad covers x 126 to 170 like the old one. On the real finger its last 7 mm are a 3.5 mm gap and the first 3 mm of
the moving cap, so the model has slightly more heel and slightly less toe than the CAD.

Contact friction. In the home scenes the article has contact priority 1, so MuJoCo takes friction from the article
alone and ignores what the pads say. That stays the rule: every earlier result used it. A cap that grips better
or worse than the printed finger is a factor on the article's own friction, applied to strip and nose only:

    mu(toe, article) = factor * mu(article)          mu(heel, article) = mu(article)

With factor 1, the default, nothing is written and models are unchanged. Otherwise pairs() writes one explicit
contact pair per toe geom and article geom. No factor has been measured. Fingers against supports are not touched.
"""
import contextlib
import functools
import json
from math import sqrt
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from robot import cad_load
from robot.machine import DARK, METAL, ORANGE, vec
from robot.pendulum import M1

from . import params as P

HERE = Path(__file__).resolve().parent
PAD = 'condim="4" friction=".85 .004 .0001" mass="0"'
FORCE = 31.5                # N per jaw, the G7 setting
SPRINGS = ("off", "ideal", "lock")


@functools.lru_cache(maxsize=1)
def manifest():
    data = json.loads((HERE / "manifest.json").read_text())
    if data["params_sha256"] != P.sha():
        raise ValueError("manifest.json was made from other parameters: run hardware.hand.export again")
    return data


def boxes(hand):
    """name: (low corner, high corner) of the +y finger when closed and of the frame, mm."""
    h = P.HANDS[hand]
    return dict(pad=((P.HEEL, 0., -h.heel / 2.), (P.TOE, h.root, h.heel / 2.)),
                strip=((P.TOE, 0., -P.TOE_WIDTH / 2.), (P.FLAT_END, P.TOE_THICK, P.TOE_WIDTH / 2.)),
                stem=((P.LEG[0], P.SKIN, -25.5), (P.HEEL, h.root, 25.5)),
                carrier=((88., -P.half(h), -P.SPAN), (P.FRONT, P.half(h), P.SPAN)))


def shape(hand, name, sign=1):
    """type, pos and size of one collision geom in metres."""
    if name == "nose":
        r = P.TOE_THICK / 2.
        return dict(type="cylinder", pos=vec(np.array([P.FLAT_END, sign * r, 0.]) * 1e-3), size=vec(np.array([r, P.TOE_WIDTH / 2.]) * 1e-3))
    lo, hi = (np.array(x) * 1e-3 for x in boxes(hand)[name])
    mid = .5 * (lo + hi) * [1., sign, 1.]
    return dict(type="box", pos=vec(mid), size=vec(.5 * (hi - lo)))


def body(hand, key):
    b = manifest()["hands"][hand]["bodies"][key]
    return b["g"], np.array(b["mm"]), np.array(b["g_mm2"])


def geom(name, color, extra="", **where):
    return ET.fromstring(f'<geom name="{name}" rgba="{color}" {extra}/>' if not where else
                         f'<geom name="{name}" {" ".join(f"{k}=" + chr(34) + v + chr(34) for k, v in where.items())} rgba="{color}" {extra}/>')


def fill(node, hand, stem, spring):
    """Geoms, masses and the toe of one finger body. ``stem`` is tag plus l or r."""
    side, sign = stem[1], 1 if stem[1] == "l" else -1
    node.append(geom(stem + "stem", DARK, 'mass="0"', **shape(hand, "stem", sign)))
    node.append(geom(stem + "pad", ORANGE, PAD, **shape(hand, "pad", sign)))
    toe = [geom(stem + n, ORANGE, PAD, **shape(hand, n, sign)) for n in ("strip", "nose")]
    if spring == "off":
        cad_load.inertia(node, cad_load.combine([body(hand, side), body(hand, side + "tip")]))
        node.extend(toe)
        return
    cad_load.inertia(node, body(hand, side))
    mass = body(hand, side + "tip")[0] * 1e-3
    k = 1000. * P.K_TIP
    child = ET.SubElement(node, "body", name=stem + "tip")
    ET.SubElement(child, "joint", name=stem + "give", type="slide", axis="1 0 0", range=f"{-1e-3 * P.GIVE} {1e-3 * P.OUT}",
                  stiffness=f"{k:.10g}", damping=f"{.3 * sqrt(k * mass):.6g}", solreflimit=".002 1", solreffriction=".002 1")
    cad_load.inertia(child, body(hand, side + "tip"))
    child.extend(toe)


def edit(doc, hand, tags="ab", spring="ideal", palm=None):
    """Replace the hands of a compiled G7 machine. The palm with its two roll drives stays at 160 mm, because the
    drives need it. ``palm`` (full width in mm) is only for what-if studies of a wrist that does not exist."""
    if spring not in SPRINGS or hand not in P.HANDS:
        raise ValueError(f"Unknown hand {hand} or spring {spring}")
    for tag in tags:
        wrist = doc.find(f".//body[@name='{tag}wrist']")
        guide = doc.find(f".//geom[@name='{tag}guide']")
        frame = guide if guide is not None else doc.find(f".//geom[@name='{tag}carrier']")
        for k, v in shape(hand, "carrier").items():
            frame.set(k, v)
        case = doc.find(f".//geom[@name='{tag}palm']")
        roll = cad_load.stationary("guard", float(case.get("mass")) / .365)[0]
        if palm:
            size = case.get("size").split()
            case.set("size", " ".join((size[0], f"{.0005 * palm:.10g}", size[2])))
        sled = doc.find(f".//body[@name='{tag}sled']")
        for node, parts in ((wrist, roll if sled is not None else roll + [body(hand, "fixed")]), (sled, [body(hand, "fixed")])):
            if node is not None:
                node.remove(node.find("inertial"))
                cad_load.inertia(node, cad_load.combine(parts))
        for side in "lr":
            stem = tag + side
            node = doc.find(f".//body[@name='{stem}finger']")
            for child in [c for c in node if c.tag in ("geom", "inertial", "body")]:
                node.remove(child)
            node.find("joint").set("range", f"0 {.0005 * P.HANDS[hand].opening:.10g}")
            fill(node, hand, stem, spring)


def variants():
    """Edits for fable.hardware.VARIANTS. hand_pair is the buildable version of Fable's flatmixed."""
    from fable.hardware import flat_forearm
    put = lambda *a, **k: functools.partial(edit, hand=a[0], tags=a[1], **k)
    pair = put("slim", "a"), put("broad", "b")
    return {"hand_broad": (put("broad", "ab"),), "hand_slim": (put("slim", "ab"),), "hand_pair": (flat_forearm, *pair),
            "hand_pair_tube": pair, "hand_pair_rigid": (flat_forearm, put("slim", "a", spring="off"), put("broad", "b", spring="off")),
            "hand_pair_palm132": (flat_forearm, put("slim", "a", palm=132.), put("broad", "b"))}


def aliases(model):
    """robot.pad_shape.aliases for a toe on a body of its own: strip and nose still count as the finger's one pad."""
    out = {}
    for i in range(model.ngeom):
        name = model.geom(i).name
        if name[:2] in ("al", "ar", "bl", "br") and name[2:] in ("nose", "strip"):
            pad, body = model.geom(name[:2] + "pad").id, int(model.geom_bodyid[i])
            if model.geom_bodyid[pad] not in (body, model.body_parentid[body]):
                raise ValueError("A tip collision must belong to its finger")
            out[i] = pad
    return out


@contextlib.contextmanager
def installed():
    """Variants by name in fable.hardware, and a scorer that accepts the sprung toe. Everything is put back at the end."""
    from fable import hardware
    from robot import pad_shape
    kept, old = dict(hardware.VARIANTS), pad_shape.aliases
    try:
        hardware.VARIANTS.update(variants())
        pad_shape.aliases = aliases
        yield
    finally:
        pad_shape.aliases = old
        hardware.VARIANTS.clear()
        hardware.VARIANTS.update(kept)


def capabilities(hand):
    """What a driver or a RobotSpec may promise for this hand. Calculated, not measured."""
    return dict(max_open_m=1e-3 * P.HANDS[hand].opening, max_force_N=round(min(FORCE, P.grip_force(P.FORCE_SHARE)), 1),
                steady_force_N=round(P.grip_force(1. / 3.), 1), max_speed_m_s=.03, tip_span_m=1e-3 * P.TOE_WIDTH,
                tip_give_m=1e-3 * P.GIVE, tip_N_per_m=1000. * P.K_TIP, params_sha256=P.sha())


def pairs(toes, article, mu, factor):
    """Explicit contacts for a cap whose friction is ``factor`` times the article's. Empty for factor 1."""
    if factor == 1.:
        return []
    f = f"{factor * mu:.10g}"
    return [f'<pair geom1="{a}" geom2="{b}" condim="4" friction="{f} {f} .003 .0001 .0001" solref=".005 1" solimp=".94 .99 .001"/>'
            for a in toes for b in article]


# --- bench -----------------------------------------------------------------------------------------------
ARM = 23000., 500.          # N/m and N s/m of the driven slides, the lift stiffness of the outboard robot
JAW = 175000., 6000.        # N/m and N s/m per jaw. The force limit is on the sum, as in robot/rack.py


def bench(tag, hand, pos, quat, gap, spring="ideal"):
    """(body xml, actuators, equality) of a hand whose frame origin starts at ``pos``. The jaw actuators are position
    loops with a force limit, as the servo's torque limit works, and carry the reflected inertia of the motor."""
    root = ET.Element("body", name=tag + "hold", pos=vec(pos), gravcomp="1")
    for a, axis in zip("xyz", ("1 0 0", "0 1 0", "0 0 1")):
        ET.SubElement(root, "joint", name=tag + a, type="slide", axis=axis)
    wrist = ET.SubElement(root, "body", name=tag + "wrist", quat=vec(quat), gravcomp="1")
    cad_load.inertia(wrist, body(hand, "fixed"))
    wrist.append(geom(tag + "carrier", METAL, 'mass="0"', **shape(hand, "carrier")))
    act = [f'<position name="{tag}{a}" joint="{tag}{a}" kp="{ARM[0]}" kv="{ARM[1]}"/>' for a in "xyz"]
    for side, sign in (("l", 1), ("r", -1)):
        stem = tag + side
        node = ET.SubElement(wrist, "body", name=stem + "finger", gravcomp="1")
        ET.SubElement(node, "joint", name=stem, type="slide", axis=f"0 {sign} 0", range=f"0 {.0005 * P.HANDS[hand].opening:.10g}",
                      armature=f"{M1.inertia / (2. * (1e-3 * P.R_PITCH)**2):.6g}", damping="20")
        fill(node, hand, stem, spring)
        for child in node.findall("body"):
            child.set("gravcomp", "1")
        act.append(f'<position name="{stem}" joint="{stem}" kp="{JAW[0]}" kv="{JAW[1]}" forcerange="-{FORCE} {FORCE}"/>')
    ET.SubElement(root, "inertial", mass=".05", pos="0 0 0", diaginertia="1e-5 1e-5 1e-5")
    return (ET.tostring(root, encoding="unicode"), act,
            f'<joint joint1="{tag}l" joint2="{tag}r" polycoef="0 1 0 0 0" solref=".003 1" solimp=".94 .99 .001"/>')
