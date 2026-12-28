"""The wrist behind the palm, from the axle to the forearm tube, with the seat of the force sensor. NOT RELEASED: calculated and drawn, nothing built. Same frame as cad.py, mm.

  /path/to/cad/python -B -m hardware.hand.wristcad --out <folder>      drawings (DXF) of every sheet part, print plates and page of the printed ones, STEP files, pictures

They go to a folder of their own, WRIST_NOT_RELEASED, and never beside the hands: export.py writes neither into the print folder. From the palm to the forearm:
  palm      the 12 mm axle that turns with the palm, and a pinion with a disc on the horn of each roll servo
  foot      two bearings for the axle, one in a plate, one in the fixed 44-tooth roll wheel, four spacers between the two, a printed spool for the cable; below, three sheets that hold both leaves
  leaf      two strips of spring steel. Bending, side force and twist go through them
  cell      a 50 kg bar that hangs behind the unit. Its lower end is screwed on the bracket of the foot, an M3 ties the upper one to the hub. It takes nearly all of a push or a pull
  hub       three sheets above the leaves, two with legs that hold the M6 of the pitch axis between them, a bar with threads in front, and the two toothed pitch wheels
  yoke      two arms with bearings, cheeks and pitch servos, each pinion on a neck in a bearing of its own, two cross plates, a tube as spindle, through which the cables go, and on top of it the yaw pulley with a clutch in it
  forearm   a cage of four sheets round the end of the square tube, two bearings, two yaw servos on a plate, one belt. The servo pulleys turn on pins that hang from a bridge, the horns only turn them. Two long screws press from the plate on the cage against
            the pull of the belt. The arms of the yoke pass under the cage when the hand turns around z
  cable     from the coil at the roll joint under the foot to a mast behind it, in a free loop past the pitch axis into the spindle, over the clutch into the forearm tube: rooms(), loop.py
Putting it together: STEPS. export.py moves every part in along its way and tries for every screw whether head and key have a free path, and for the nuts whether a spanner has. Nobody has
tried it with parts in the hand. What each part holds: cell.py for the unit with the sensor, yoke.py for the rest. GRADE says what may be tried and what is an idea.
WHAT THE LASER LEAVES TO DO BY HAND stands on the page: BY_HAND. SCREWS has the strength class of every screw. Seats, slots and teeth have room for the .127 mm by which the shop may miss a width, wristparams.py. FIRST lists the pieces to order before the rest.
Where it comes from: two parallel leaves and a single point cell are standard elements. The arms, cross plates and the one belt round three pulleys follow the simulated robot, robot/package.py.
No drawing of somebody else was used but the outside dimensions of the bought parts, see NOTICE.
"""
import argparse
from functools import lru_cache
from math import acos, asin, atan2, cos, degrees, pi, radians, sin, sqrt
from pathlib import Path

import cadquery as cq

from . import params as P, teeth, wristparams as W
from .cad import HEAD, box, extrude, rod, roll_servo, servo, solid

HEADS = dict(HEAD, flat4=(4.48, 4.48 - 2.15), flat2=(1.9, 1.9 - 1.), button5=(4.75, 2.75), socket4=(3.5, 4.), socket5=(4.25, 5.), socket6=(5., 6.), hex5=(4.62, W.JACK["head"]), set3=(1.5, 0.), nut4=(3.5, 3.2), nut5=(4., 4.7), lock5=(4., 5.),
             nut6=(5., 5.))             # ISO 4762 and 10642: radius, height; ISO 4017: over the corners; ISO 4032 and DIN 985: half of the width over the flats, height
WEIGHT = dict(board=2.3, pitch_servo=P.SERVO_G, yaw_servo=P.SERVO_G, bearing_rear=6., bearing_front=6., ball=14., neck=26., yaw_ball_low=38., yaw_ball_high=38., pulley_ball=12., belt=26., tube30=0.)      # g of bought parts, from catalogues. The forearm tube is not the wrist's
G = dict(al7=2.81, al6=2.70, al5=2.68, steel=7.85, spring=7.85, petg=1.27, alu=2.70, cell=2.78, brass=8.4, lining=2.)       # g/cm3
FRONT_, BACK, UP, DOWN, LEFT, RIGHT = (1, 0, 0), (-1, 0, 0), (0, 0, 1), (0, 0, -1), (0, 1, 0), (0, -1, 0)
# name: (moves with, material, how it is made, how many are alike). A name with +1 has a twin on the other side
PARTS = {
    "axle": ("palm", "steel", "12 mm shaft with an M6 thread, sawn", 1), "roll_pinion+1": ("palm", "al7", ".250 sheet", 2), "disc+1": ("palm", "al5", ".090 sheet", 2),
    "plate": ("foot", "al7", ".250 sheet", 1), "roll_wheel": ("foot", "al7", ".190 sheet", 1), "bearing_rear": ("foot", "steel", "bought", 1), "bearing_front": ("foot", "steel", "bought", 1),
    "post0": ("foot", "alu", "bought", 4), "spool": ("foot", "petg", "printed", 1), "front": ("foot", "al7", ".190 sheet", 1),
    "foot_a": ("foot", "al7", ".250 sheet", 3), "bracket": ("foot", "al7", ".250 sheet", 1), "pad_a": ("foot", "al7", ".250 sheet", 2), "cell": ("foot", "cell", "bought", 1),
    "leaf_front": ("leaf", "spring", ".015 spring steel", 2),
    "comb_a": ("hub", "al7", ".250 sheet", 2), "crown": ("hub", "al7", ".250 sheet", 1), "clamp_front": ("hub", "al7", ".125 sheet", 2), "nutbar": ("hub", "al7", ".250 sheet", 1), "tongue": ("hub", "al7", ".190 sheet", 1),
    "tube": ("hub", "alu", "bought", 1), "pitch_wheel+1": ("hub", "al7", ".250 sheet", 2), "ring+1": ("hub", "steel", "bought", 2), "tray": ("foot", "petg", "printed", 1), "board": ("foot", "petg", "bought", 1),
    "arm+1": ("yoke", "al6", ".250 sheet", 2), "cheek_in+1": ("yoke", "al6", ".125 sheet", 2), "cheek_out+1": ("yoke", "al6", ".125 sheet", 2), "cheek_shim+1": ("yoke", "spring", ".015 spring steel", 2), "ball+1": ("yoke", "steel", "bought", 2),
    "ball_ring+1": ("yoke", "spring", ".015 spring steel", 2), "shim+1": ("yoke", "steel", "bought", 2),
    "cross_low": ("yoke", "al6", ".250 sheet", 2), "spindle": ("yoke", "alu", "tube, sawn", 1),
    "pinion+1": ("yoke", "steel", ".250 sheet steel", 2), "neck+1": ("yoke", "steel", "bought", 2), "core_a+1": ("yoke", "al7", ".190 sheet", 4), "dowel_a+1": ("yoke", "steel", "bought", 4), "pitch_servo+1": ("yoke", "petg", "bought", 2),
    "yaw_shim": ("yoke", "petg", "printed", 1), "pulley_ring": ("yoke", "petg", "printed", 1), "hub": ("yoke", "al7", ".190 sheet", 1), "lining_a": ("yoke", "lining", "bought, cut by hand", 2), "rim_low": ("yoke", "al7", ".190 sheet", 1),
    "rim_web": ("yoke", "al7", ".125 sheet", 1), "rim_high": ("yoke", "al7", ".125 sheet", 1), "rim_flange": ("yoke", "al5", ".090 sheet", 1), "lid": ("yoke", "al5", ".090 sheet", 1), "spring0": ("yoke", "steel", "bought", 6),
    "cage_top": ("forearm", "al7", ".190 sheet", 1), "cage_low": ("forearm", "al7", ".190 sheet", 1), "cage_side+1": ("forearm", "al6", ".125 sheet", 2), "yaw_ball_low": ("forearm", "steel", "bought", 1), "yaw_ball_high": ("forearm", "steel", "bought", 1),
    "servo_plate": ("forearm", "al6", ".125 sheet", 1), "strip": ("forearm", "al6", ".125 sheet", 1), "yaw_servo+1": ("forearm", "petg", "bought", 2), "pulley_shim+1": ("forearm", "spring", ".015 spring steel", 2), "pulley_disc+1": ("forearm", "al5", ".090 sheet", 2), "pulley_low+1": ("forearm", "al7", ".190 sheet", 4),
    "pulley_ball+1": ("forearm", "steel", "bought", 2), "pulley_pin+1": ("forearm", "steel", "bought", 2), "bridge": ("forearm", "al7", ".190 sheet", 1), "stand0": ("forearm", "alu", "bought", 3),
    "belt": ("forearm", "petg", "bought", 1), "tube30": ("forearm", "alu", "the forearm itself", 1)}
TWINS = {"post1": "post0", "post2": "post0", "post3": "post0", "foot_b": "foot_a", "foot_c": "foot_a", "leaf_rear": "leaf_front", "comb_b": "comb_a", "clamp_rear": "clamp_front",
         "cross_high": "cross_low", "pad_b": "pad_a", "dowel_b+1": "dowel_a+1", "core_b+1": "core_a+1", "lining_b": "lining_a", "pulley_high+1": "pulley_low+1",
         **{f"spring{i}": "spring0" for i in range(1, W.CLUTCH["screws"])}, **{f"stand{i}": "stand0" for i in range(1, len(W.STAND["at"]))}}
PRINTED = {"spool": "x-", "tray": "z-", "pulley_ring": "z-", "yaw_shim": "z-"}      # and the side that lies on the bed
SOLID = "pulley_ring", "yaw_shim"         # printed full
SUPPORTS = "spool",      # its flange hangs 1.7 mm over the bed
KEY = 80.                   # mm of free way behind the head of a screw: a hexagon key and two fingers
SPANNER = {3.: (13., 3.), 4.: (16., 3.5), 5.: (18., 4.), 6.: (22., 5.)}          # width and thickness of the head of an open spanner. Usual sizes, not looked up


def names():
    """Every body of the wrist but the screws: (name, the part that it is a copy of)."""
    out = []
    for n in [*PARTS, *TWINS]:
        like = TWINS.get(n, n)
        out += [(n, like)] + ([(n[:-2] + "-1", like)] if n.endswith("+1") else [])
    return out


def both(points):
    """The +y half of a (y, z) outline, from the middle at the top to the middle at the bottom, and its mirror image."""
    out = []
    for q in [*points, *[(-y, z) for y, z in reversed(points)]]:
        if not out or abs(q[0] - out[-1][0]) + abs(q[1] - out[-1][1]) > 1e-9:
            out.append(q)
    return out[:-1] if abs(out[0][0] - out[-1][0]) + abs(out[0][1] - out[-1][1]) < 1e-9 else out


def upright(points, y0, y1):
    """An (x, z) outline between two y."""
    return cq.Workplane("XZ", origin=(0, max(y0, y1), 0)).polyline([tuple(map(float, p)) for p in points]).close().extrude(abs(y1 - y0)).val()


def flat(points, z0, z1):
    """An (x, y) outline between two z."""
    return cq.Workplane("XY", origin=(0, 0, z0)).polyline([tuple(map(float, p)) for p in points]).close().extrude(z1 - z0).val()


def gear(pair, small=False, play=W.PLAY):
    """Outline of the large or the small wheel of a pair, teeth.py, a tooth on the first axis."""
    return teeth.outline(W.TEETH[pair][small], play, W.SHIFT[pair] if small else -W.SHIFT[pair], W.CORNER[pair])


def cone(r0, r1, length, at, way):
    return cq.Solid.makeCone(r0, r1, length, cq.Vector(*at), cq.Vector(*way))


# --- screws ------------------------------------------------------------------------------------------------------------
def fasteners():
    """Every screw as a dict: name, group it moves with, head, thread, length, seat (where its head rests), way of the tip, through (parts with a clearance hole), into (the part with its
    thread), nut (|way| from the seat to the near face, kind) and extra nuts for the M3 of the cell."""
    out = []
    def put(name, group, head, d, long, seat, way, through=(), into=None, nut=None):
        out.append(dict(name=name, group=group, head=head, d=d, long=long, seat=seat, way=way, through=through, into=into, nut=nut))
    layers = "leaf_rear", "leaf_front"
    for i, (y, z) in enumerate(W.HUB_M5):                           # from behind into one bar with three threads: no spanner would get at nuts there
        put(f"hub{i}", "hub", "socket5", 5., 40., (-W.TONGUE[1], y, z), FRONT_, ("tongue", "clamp_rear", "comb_a", "comb_b", "crown", "clamp_front", *layers), "nutbar")
    for i, (y, z) in enumerate(W.FOOT_M5):                          # from behind into the bearing plate
        put(f"foot{i}", "foot", "socket5", 5., 40., (-W.BRACKET[1], y, z), FRONT_, ("bracket", "foot_a", "foot_b", "foot_c", "front", *layers), "plate")
    for i, (y, z) in enumerate(W.POSTS):                            # from the front through the roll wheel. Countersunk by hand: the pinions and the palm pass in front
        put(f"post{i}", "foot", "flat4", 4., 30., (W.WHEEL[1], y, z), BACK, ("roll_wheel",), "plate")
    (front, back), low = W.cell_x(), W.PULL_Z - W.CELL["holes"]
    put("cell_low", "foot", "socket5", 5., 30., (-W.OUTER - W.HEAD_SINK[1], 0., low), BACK, ("bracket", "pad_a", "pad_b"), "cell")          # its head lies in a counterbore
    put("cell_top", "hub", "button3", 3., 30., (back - W.WASHER[0], 0., W.PULL_Z), FRONT_, (), "tongue")
    (a, y, z), (u, _, t), (p, q) = W.BOARD["at"], W.BOARD["size"], W.BOARD["holes"]
    for i, (v, w) in enumerate(((1, 1), (-1, -1))):                 # two of its four holes are enough
        put(f"board{i}", "foot", "button25", 2.5, 6., (a + u / 2. + v * p / 2., y + t, z + W.BOARD["size"][1] / 2. + w * q / 2.), RIGHT, (), "tray")
    far = W.GEAR_Y[1] + W.RING[2]
    put("axis", "hub", "socket6", 6., 80., (0., far, 0.), RIGHT, ("tube", "pitch_wheel+1", "pitch_wheel-1"), nut=(2. * far, "nut6"))
    for s, side in ((1, "+1"), (-1, "-1")):
        put("roll_mid" + side, "palm", "button3", 3., 14., (W.ROLL_PINION[0], s * P.ROLL_Y, 0.), FRONT_, ("roll_pinion" + side, "disc" + side))
        turns_ = [(P.HORN * cos(radians(t)), P.HORN * sin(radians(t))) for t in (0, 90, 180, 270)]
        for i, (p, q) in enumerate(turns_):                         # the set screws that carry the torque of a horn. They are turned into it before anything goes on. Their holes: horn_pins()
            for name, group, at, way in (("roll", "palm", (W.HORN_X, s * (P.ROLL_Y + p), q), FRONT_), ("pitch", "yoke", (p, s * W.PITCH_HORN, W.AXIS + q), (0, s, 0)),
                                         ("yaw", "forearm", (W.PULLEY["x"] + p, s * W.PULLEY["y"] + q, W.YAW_HORN), DOWN)):
                long, out_ = W.SET[name]
                put(f"{name}_set{i}{side}", group, "set3", 3., long, tuple(a - out_ * b for a, b in zip(at, way)), way)
        for i, (x, z) in enumerate(servo_holes()):                  # flush in the outer cheek: the seal of the neck bearing turns .38 mm in front of one of them
            put(f"pitch_case{i}{side}", "yoke", "flat2", 2., 8., (x, s * W.CHEEK[1][0], z), (0, s, 0), ("cheek_out" + side,))
        put("pitch_mid" + side, "yoke", "button3", 3., 6., (0., s * W.PITCH_HORN, W.AXIS), (0, s, 0))            # holds the horn on its shaft and nothing else
        for i, (x, z) in enumerate((v * x, z) for x, z in W.CHEEK_M3 for v in (1, -1)):
            put(f"cheek{i}{side}", "yoke", "button3", 3., 12., (x, s * W.CHEEK[1][1], z), (0, -s, 0), ("cheek_out" + side, "cheek_shim" + side, "cheek_in" + side), "arm" + side)
        for name, (z0, z1) in zip(("cross_low", "cross_high"), W.CROSS):
            put(f"{name}{side}", "yoke", "socket5", 5., 16., (0., s * W.ARM[1], .5 * (z0 + z1)), (0, -s, 0), ("arm" + side,), nut=(W.ARM[1] - 20.4, "nut5"))
        put("pulley_mid" + side, "forearm", "button3", 3., 6., (W.PULLEY["x"], s * W.PULLEY["y"], W.YAW_HORN), DOWN)
        for i, (x, y) in enumerate(servo_holes(True)):
            put(f"yaw_case{i}{side}", "forearm", "flat2", 2., 6., (W.PULLEY["x"] + x, s * W.PULLEY["y"] + y, W.SERVO_PLATE[1]), DOWN, ("servo_plate",))
        for i, x in enumerate(W.CAGE["bolts"]):                     # beside the tube, from below into the upper plate
            put(f"cage{i}{side}", "forearm", "socket5", 5., 40., (x, s * W.CAGE["bolt_y"], W.CAGE["low"][0]), UP, ("cage_low",), "cage_top")
    wide = W.CAGE["side"][1]
    put("cage_pin", "forearm", "socket5", 5., 45., (W.CAGE["pin"], wide, W.FORE_TUBE["z"]), RIGHT, ("cage_side+1", "tube30", "cage_side-1"), nut=(2. * wide, "lock5"))
    for i, x in enumerate(W.PLATE_BOLTS):
        put(f"plate{i}", "forearm", "socket5", 5., 45., (x, 0., W.SERVO_PLATE[1]), DOWN, ("servo_plate", "strip", "tube30"), nut=(W.SERVO_PLATE[1] - 105., "lock5"))
    for i, s in enumerate((1, -1)):                                 # the stop of the servo plate. The head looks forward and presses on the cage
        put(f"jack{i}", "forearm", "hex5", 5., W.JACK["long"], (jack_x(), s * W.JACK["y"], .5 * sum(W.SERVO_PLATE)), BACK, nut=(jack_x() - W.JACK["nut"] - HEADS["nut5"][1], "nut5"))
    for i, (x, y) in enumerate(clutch_at()):
        put(f"clutch{i}", "yoke", "button3", 3., 12., (x, y, W.LID_Z[1] + W.CLUTCH["stack"]), DOWN, ("lid",), "hub")
    for i, (x, y) in enumerate(W.STAND["at"]):                      # from below, before the plate lies on the tube
        put(f"stand{i}", "forearm", "button5", 5., 20., (W.PULLEY["x"] + x, y, W.SERVO_PLATE[0]), UP, ("servo_plate",), "bridge")
    return out


def clutch_at():
    """(x, y) of the six M3 of the clutch."""
    n, r = W.CLUTCH["screws"], W.CLUTCH["at"]
    return [(r * cos(2. * pi * k / n), r * sin(2. * pi * k / n)) for k in range(n)]


def jack_x():
    """x at which the shank of the two screws that hold the servo plate back begins, behind their heads."""
    return W.CAGE["prong"][0] - W.JACK["head"]


def servo_holes(yaw=False):
    """The three screws in the front of a case: (x, z) at the cheek, long side up, or (x, y) from the shaft at the yaw plate, long side back."""
    return [(-y, z) for y, z in P.SERVO_HOLES] if yaw else [(z, W.AXIS + y) for y, z in P.SERVO_HOLES]


def shape(f):
    """(shank with its head, its nuts) as solids. Shanks as thick as the thread."""
    at, way = cq.Vector(*f["seat"]), cq.Vector(*f["way"])
    r, tall = HEADS[f["head"]]
    shank = cq.Solid.makeCylinder(f["d"] / 2., f["long"], at, way)
    if not tall:
        return solid(shank), []
    head = cone(r, f["d"] / 2., r - f["d"] / 2., f["seat"], f["way"]) if f["head"].startswith("flat") else cq.Solid.makeCylinder(r, tall, at + way * -tall, way)
    nuts = []
    if f["nut"]:
        r, tall = HEADS[f["nut"][1]]
        u = cq.Vector(0, 1, 0) if f["way"][0] else cq.Vector(1, 0, 0)          # two flats look this way
        face = cq.Workplane(cq.Plane(at + way * f["nut"][0], u, way)).polyline([(2. * r / sqrt(3.) * cos(radians(30. + 60. * k)), 2. * r / sqrt(3.) * sin(radians(30. + 60. * k))) for k in range(6)]).close()
        nuts.append(face.extrude(tall).val().cut(cq.Solid.makeCylinder(f["d"] / 2., f["long"], at, way)))
    return solid(shank.fuse(head)), nuts


def cell_nuts():
    """The two M3 nuts on the screw of the cell: (name, x from, x to). One clamps the cell against the head, the other locks the thread in the tongue."""
    front = W.cell_x()[0] + W.WASHER[0]
    return ("cell_nut", front, front + W.NUT3), ("tongue_nut", -W.TONGUE[1] - W.NUT3, -W.TONGUE[1])


def drilled(item, name, but=" "):
    """The holes of all screws in one part: clearance where a screw goes through, core where it has its thread, a cone below a flat head. Without those of the screws whose names begin with ``but``."""
    cuts = []
    for f in fasteners():
        if name not in f["through"] and name != f["into"] or f["name"].startswith(but):
            continue
        wide = W.HOLES[f["d"]][name == f["into"]] / 2.
        at, way = cq.Vector(*f["seat"]), cq.Vector(*f["way"])
        cuts.append(cq.Solid.makeCylinder(wide, f["long"] + (32. if name == f["into"] else 60.), at + way * -30., way))
        if f["head"].startswith("flat") and name in ("roll_wheel", "cheek_out+1", "servo_plate"):
            r = HEADS[f["head"]][0]
            cuts.append(cone(r, wide, r - wide, f["seat"], f["way"]))
    return item.cut(*cuts) if cuts else item


# --- parts -------------------------------------------------------------------------------------------------------------
LAYERS = dict(comb_a=(-W.HALF, -W.CORE), comb_b=(W.CORE, W.HALF), crown=(-W.CORE, W.CORE), foot_a=(-W.HALF, -W.CORE), foot_b=(-W.CORE, W.CORE), foot_c=(W.CORE, W.HALF),
              leaf_rear=(-W.OUTER, -W.HALF), leaf_front=(W.HALF, W.OUTER), clamp_rear=(-W.TONGUE[0], -W.OUTER), clamp_front=(W.OUTER, W.TONGUE[0]), tongue=(-W.TONGUE[1], -W.TONGUE[0]), nutbar=(W.TONGUE[0], W.TONGUE[0] + W.SHEET4),
              bracket=(-W.BRACKET[1], -W.BRACKET[0]), front=W.FRONT_X, plate=W.PLATE_X, roll_wheel=W.WHEEL)
low, high = W.LEAF["z"]
FOOT_LINE = [(W.WIDE, low), (W.WIDE, -20.), (15., W.LOW), (0., W.LOW)]
OUTLINES = dict(
    comb=[(0., W.TOP), (17., W.TOP), (W.HUB_WIDE, W.TOP - 1.), (W.HUB_WIDE, W.TAB[1]), (W.GEAR_Y[1], W.TAB[1]), (W.GEAR_Y[1], W.TAB[0]), (W.HUB_WIDE, W.TAB[0]), (W.HUB_WIDE, W.LEGS[1]), (W.LEGS[0], W.LEGS[1]), (W.LEGS[0], high), (0., high)],
    crown=[(0., W.TOP), (17., W.TOP), (W.HUB_WIDE, W.TOP - 1.), (W.HUB_WIDE, W.CROWN_LOW), (0., W.CROWN_LOW)],
    clamp=[(0., W.TOP), (16.6, W.TOP), (W.WIDE, W.TOP - .8), (W.WIDE, high), (0., high)],
    nutbar=[(0., W.NUTBAR[0]), (16.6, W.NUTBAR[0]), (W.WIDE, W.NUTBAR[0] - .8), (W.WIDE, W.NUTBAR[2]), (W.NUTBAR[4], W.NUTBAR[2]), (W.NUTBAR[3], W.NUTBAR[1]), (0., W.NUTBAR[1])],
    foot=[(0., low), *FOOT_LINE],
    leaf=[(0., W.TOP), (16.6, W.TOP), (W.WIDE, W.TOP - .8), (W.WIDE, high + 1.5), (W.LEAF["wide"] / 2., high), (W.LEAF["wide"] / 2., low), (W.WIDE, low - 1.5), *FOOT_LINE[1:]],
    tongue=[(0., W.TOP), (16.6, W.TOP), (W.WIDE, W.TOP - .8), (W.WIDE, high), (9., high), (6.5, 8.), (6.5, W.PULL_Z - 5.), (0., W.PULL_Z - 5.)],
    bracket=[(0., low), (W.WIDE, low), (W.WIDE, -20.), *W.BRACKET_LOW, (0., W.BRACKET_LOW[1][1])],
    plate=[(0., 13.1), (6.5, 13.1), (9.5, 12.), (14., 12.), (W.WIDE, 9.5), (W.WIDE, -23.), (15., W.PLATE_LOW), (0., W.PLATE_LOW)])
SEAT = .5 * (W.RACE[1] + W.GLUED)   # radius of the seats of the two bearings of the axle


def bush(axis, outer, bore, a, b, u, v):
    return solid(rod(axis, outer / 2., a, b, u, v).cut(rod(axis, bore / 2., a - 1., b + 1., u, v)))


def horn_pins(axis, a, b, u, v, r=W.PIN):
    """Four holes for the set screws that stand out of a servo horn."""
    spots = [(P.HORN * cos(radians(t)), P.HORN * sin(radians(t))) for t in (0, 90, 180, 270)]
    return [rod(axis, r, min(a, b), max(a, b), u + p, v + q) for p, q in spots]


def dowels(r, a, b):
    """The two pins of a pitch pinion, or their holes, between two y: they stand between the holes of the horn."""
    d = W.DOWEL[0] * sqrt(.5)
    return [rod("y", r, a, b, s * d, W.AXIS + s * d) for s in (1, -1)]


def turn(item, axis, angle, at=(0., 0., 0.)):
    return item.rotate(cq.Vector(*at), cq.Vector(*[a + b for a, b in zip(at, axis)]), angle)


def mirrored(item):
    return item.mirror("XZ")


def layer(base):
    """One sheet of the pitching unit as the laser leaves it."""
    kind = dict(comb_a="comb", comb_b="comb", foot_a="foot", foot_b="foot", foot_c="foot", front="foot", leaf_rear="leaf", leaf_front="leaf", clamp_rear="clamp", clamp_front="clamp").get(base, base)
    out = extrude(both(OUTLINES[kind]), *LAYERS[base])
    if base == "plate":
        out = out.cut(rod("x", SEAT, 0., 60., 0., 0.))
    if kind not in ("leaf", "nutbar"):
        y0, y1, z0, z1 = W.WINDOWS[kind in ("foot", "bracket", "plate")]
        out = out.cut(*[box(-60., 60., *sorted((s * y0, s * y1)), z0, z1) for s in (1, -1)])
    return solid(drilled(out, base))


@lru_cache(maxsize=None)
def build(name):
    """One part at rest, in its place."""
    side = -1 if name.endswith("-1") else 1
    base = name[:-2] if name[-2:] in ("+1", "-1") else name
    if side < 0:
        return solid(mirrored(build(base + "+1")))
    if base == "bracket":                                           # and the counterbore that is cut by hand
        return solid(layer(base).cut(rod("x", W.HEAD_SINK[0] / 2., -W.OUTER - W.HEAD_SINK[1], 0., 0., W.PULL_Z - W.CELL["holes"])))
    if base in LAYERS and base not in ("roll_wheel",):
        return layer(base)
    if base == "roll_wheel":
        return solid(drilled(extrude(gear("roll"), *W.WHEEL).cut(rod("x", SEAT, 0., 60., 0., 0.)), base))
    if base == "axle":
        return solid(rod("x", P.AXLE, W.AXLE_END, P.AXLE_SEAT, 0., 0.).cut(rod("x", 2.5, P.AXLE_SEAT - 14., P.AXLE_SEAT + 1., 0., 0.)))
    if base in ("bearing_rear", "bearing_front"):
        a = W.REAR if base.endswith("rear") else W.FORE
        return bush("x", W.RACE[1], W.RACE[0], a, a + W.RACE[2], 0., 0.)
    if base.startswith("post"):
        return bush("x", W.POST[1], W.POST[2], W.PLATE_X[1], W.WHEEL[0], *W.POSTS[int(base[4])])
    if base == "spool":                                             # a flange on four feet round the spacers, clear of the pitch wheels and of the ends of the M5, and four walls between the spacers
        a, (r, _), foot = W.COIL["x"][0], W.COIL["r"], W.PLATE_X[1] + .05
        out = rod("x", 26., a - 1.4, a, 0., 0.).fuse(rod("x", r, a - .01, W.WHEEL[0] - .2, 0., 0.)).cut(rod("x", r - 2.8, 0., 60., 0., 0.), *[rod("x", W.POST[1] / 2. + .15, 0., 60., *q) for q in W.POSTS])
        out = out.fuse(*[rod("x", W.POST[1] / 2. + 1.6, foot, a, *q).cut(rod("x", W.POST[1] / 2. + .15, 0., 60., *q)) for q in W.POSTS])
        out = out.cut(*[rod("x", 1.2, 0., 60., 22.5 * sin(radians(t + v)), 22.5 * cos(radians(t + v))) for t in (165., 195.) for v in (-5., 5.)], *[rod("x", 2.9, 0., a, *q) for q in W.FOOT_M5],
                      *[rod("y", W.TEETH["pitch"][0] / 2. + 1. + .4, *sorted((s * 17.4, s * 27.)), 0., 0.) for s in (1, -1)])                    # the pitch wheels turn past the flange
        return solid(out)
    if base in ("pad_a", "pad_b"):
        a, (w, z1, far) = -W.BRACKET[1] - W.SHEET4 * (1 + base.endswith("b")), W.PAD
        return solid(drilled(box(a, a + W.SHEET4, -far, w, W.PULL_Z + 7.5 - W.CELL["long"], z1), base))
    if base == "cell":
        front, back = W.cell_x()
        a, mid, (r, c, m), core = W.CELL["square"] / 2., W.PULL_Z - W.CELL["holes"] / 2., W.CELL["eye"], W.CELL["core"] / 2.
        x = .5 * (front + back)
        return solid(box(back, front, -a, a, mid - W.CELL["long"] / 2., mid + W.CELL["long"] / 2.).cut(
            *[rod("y", q, -a - 1., a + 1., x, z) for q, z in ((r, mid + c), (r, mid - c), (m, mid))], *[rod("x", core, back - 1., front + 1., 0., mid + s * W.CELL["holes"] / 2.) for s in (1, -1)]))
    if base == "tube":
        return bush("y", *W.TUBE, -W.LEGS[0], W.LEGS[0], 0., 0.)
    if base == "pitch_wheel":
        return pitch_wheel()
    if base == "ring":
        return bush("y", W.RING[1], W.RING[0], W.GEAR_Y[1], W.GEAR_Y[1] + W.RING[2], 0., 0.)
    if base == "shim":
        return bush("y", 15., 9., W.GEAR_Y[1], W.GEAR_Y[1] + W.SHIM - W.AIR, 0., 0.)
    if base == "ball_ring":                                         # stays on the inner ring of the 609, where a ring of 15 mm would rub on the seal
        return bush("y", *W.BALL_RING, W.ARM[0] - W.AIR, W.ARM[0], 0., 0.)
    if base == "ball":
        return bush("y", W.BALL[1], W.BALL[0], W.ARM[0], W.ARM[0] + W.BALL[2], 0., 0.)
    if base == "tray":                                              # a clip on the lower end of the cell, which stands still against the foot, with a cable tie round both. It ends 11 mm below the middle of the cell
        (front, back), h, z0 = W.cell_x(), W.CELL["square"] / 2. + .1, W.PULL_Z + 7.5 - W.CELL["long"]
        (a, y, z), (u, w, _), (p, q), top = W.BOARD["at"], W.BOARD["size"], W.BOARD["holes"], z0 + 13.
        out = box(back - 2., front - 1., -h - 2., h + 2., z0, top).cut(box(back - .1, front, -h, h, z0 - 1., top + 1.), box(back - 3., front, -h - 3., -h - 1., z0 + 5., z0 + 9.))
        (x0, x1), (y0, y1), (tie, off), (_, _, zt) = W.MAST["x"], W.MAST["y"], W.MAST["tie"], W.LOOP["at"]       # the mast stands on a wider foot beside the clip. Two slots for the tie
        mast = box(x0, x1, y0, y1, z0, W.MAST["top"]).fuse(box(x0, x1, y0, -h - .1, z0, z0 + 5.)).cut(*[box(tie - 1.6, tie + 1.6, y0 - 1., y1 + 1., zt + s * off - .8, zt + s * off + .8) for s in (1, -1)])
        plate = box(a, a + u, h, h + 2., z, z + w).cut(box(a + u / 2. - 5., a + u / 2. + 5., h - 1., h + 3., -21.4, z + w + 1.))        # the wire of the cell leaves it there, "room_wire"
        out = out.fuse(mast, plate, *[rod("y", 2.6, h + 1.9, y, a + u / 2. + i * p / 2., z + w / 2. + j * q / 2.) for i in (1, -1) for j in (1, -1)])
        return solid(drilled(out.cut(rod("x", 3.2, back - 3., back, 0., W.PULL_Z - W.CELL["holes"])), "tray"))          # the tip of the lower M5 of the cell stands out behind it
    if base == "board":
        (a, y, z), (u, w, t), (p, q) = W.BOARD["at"], W.BOARD["size"], W.BOARD["holes"]
        return solid(box(a, a + u, y, y + t, z, z + w).cut(*[rod("y", 1.25, y - 1., y + t + 1., a + u / 2. + i * p / 2., z + w / 2. + j * q / 2.) for i in (1, -1) for j in (1, -1)]))
    if base == "roll_pinion":
        return roll_pinion()
    if base == "disc":
        return solid(drilled(rod("x", 10.5, W.ROLL_PINION[1], W.ROLL_PINION[1] + W.DISC, P.ROLL_Y, 0.).cut(*horn_pins("x", 30., 60., P.ROLL_Y, 0.)), name))
    if base == "pinion":
        return pinion()
    if base == "neck":
        return bush("y", W.NECK_BALL[1], W.NECK_BALL[0], *W.NECK_Y, 0., W.AXIS)
    if base in ("core_a", "core_b"):                                # the neck: glued into the inner ring. The set screws of the horn reach into the outer sheet, both sheets are alike
        a = W.NECK_Y[0] + W.SHEET19 * base.endswith("b")
        return solid(rod("y", .5 * (W.NECK_BALL[0] - W.GLUED), a, a + W.SHEET19, 0., W.AXIS).cut(rod("y", 3., 0., 60., 0., W.AXIS), *horn_pins("y", 0., 60., 0., W.AXIS), *dowels(W.DOWEL[2] / 2., 0., 60.)))
    if base in ("dowel_a", "dowel_b"):
        end = W.NECK_Y[0] + 2. * W.SHEET19
        return dowels(W.DOWEL[1] / 2., end - W.DOWEL[3], end)[base[-1] == "b"]
    if base == "pitch_servo":                                       # its horn looks inwards, the long side up
        item = turn(turn(servo().translate(cq.Vector(-P.SERVO_FACE, -P.AXIS_Y, 0)), (0, 0, 1), -90.), (0, 1, 0), -90.)
        return solid(item.translate(cq.Vector(0, W.CHEEK[1][1], W.AXIS)))
    if base == "arm":
        return arm()
    if base in ("cheek_in", "cheek_out"):
        return cheek(base.endswith("out"))
    if base == "cheek_shim":                                        # keeps the outer cheek off the inner ring and the seal of the neck bearing: it touches the outer ring alone
        y0, y1, u = W.CHEEK[0][1], W.CHEEK[1][0], W.HEAD_WIDE
        out = rod("y", u, y0, y1, 0., W.AXIS).fuse(box(-u, u, y0, y1, W.AXIS, W.CHEEK_TOP)).cut(rod("y", W.CHEEK_HOLE / 2., 0., 60., 0., W.AXIS))
        return solid(drilled(out, "cheek_shim+1"))
    if base in ("cross_low", "cross_high"):
        return cross(*W.CROSS[base.endswith("high")])
    if base == "spindle":
        out = bush("z", *W.SPINDLE, W.CROSS[0][0], W.SPINDLE_TOP, 0., 0.)
        return solid(drilled(out.fillet(W.SPINDLE_EDGE, [e for e in out.Edges() if e.geomType() == "CIRCLE" and abs(e.radius() - W.SPINDLE[1] / 2.) < 1e-6]), base))
    if base == "yaw_shim":
        return bush("z", W.YAW_RINGS, W.SPINDLE[0] + .2, W.CROSS[1][1], W.YAW_Z[0], 0., 0.)  # touches the inner ring only
    if base.startswith("yaw_ball"):
        z, (bore, wide, tall) = W.YAW_Z[base.endswith("high")], W.YAW_BALL[base.endswith("high")]
        return bush("z", wide, bore, z, z + tall, 0., 0.)
    if base == "pulley_ring":
        return bush("z", W.YAW_RINGS, W.SPINDLE[0] + .2, W.YAW_Z[1] + W.YAW_BALL[1][2], W.HUB_Z[0], 0., 0.)
    if base in CLUTCH_Z or base.startswith("spring"):
        return clutch(base)
    if base in ("cage_top", "cage_low"):
        return cage(base == "cage_top")
    if base == "cage_side":
        return cage_side()
    if base in ("pulley_disc", "pulley_shim"):
        x, y = W.PULLEY["x"], W.PULLEY["y"]
        r, za, zb = (W.PULLEY_RIM, *W.PULLEY_Z) if base == "pulley_disc" else (W.PULLEY_SHIM, W.YAW_HORN, W.PULLEY_Z[0])
        return solid(rod("z", r, za, zb, x, y).cut(rod("z", 3.2, 100., 200., x, y), *horn_pins("z", 100., 200., x, y)))
    if base in ("pulley_low", "pulley_high"):
        z = W.PULLEY_Z[1] + W.SHEET19 * base.endswith("high")
        x, y = W.PULLEY["x"], W.PULLEY["y"]
        return solid(flat(rim(W.PULLEY["servo"], x, y), z, z + W.SHEET19).cut(rod("z", .5 * (W.BALL608[1] + W.GLUED), 100., 200., x, y), rod("z", W.LOCK["hole"] / 2., 100., 200., x, y - W.LOCK["at"])))
    if base == "pulley_ball":
        z = .5 * sum(W.PULLEY["belt"])
        return bush("z", W.BALL608[1], W.BALL608[0], z - W.BALL608[2] / 2., z + W.BALL608[2] / 2., W.PULLEY["x"], W.PULLEY["y"])
    if base == "pulley_pin":
        return solid(rod("z", W.BALL608[0] / 2., W.BRIDGE[1] - W.PULLEY_PIN, W.BRIDGE[1], W.PULLEY["x"], W.PULLEY["y"]))
    if base == "bridge":
        return bridge()
    if base.startswith("stand"):
        (outer, bore, long), (x, y) = W.STAND["size"], W.STAND["at"][int(base[5])]
        return bush("z", outer, bore, W.SERVO_PLATE[1], W.SERVO_PLATE[1] + long + W.STAND["washer"], W.PULLEY["x"] + x, y)
    if base == "servo_plate":
        x, y, (z0, z1) = W.PULLEY["x"], W.PULLEY["y"], W.SERVO_PLATE
        out = box(x - 56., W.JACK["front"], -42., 42., z0, z1)
        out = out.cut(*[box(x + 34.5, 0., *sorted((s * W.JACK["half"], s * 60.)), z0 - 1., z1 + 1.) for s in (1, -1)], *[box(x + 14., 0., *sorted((s * 28., s * 60.)), z0 - 1., z1 + 1.) for s in (1, -1)], *nut_pockets(z0 - 1., z1 + 1.),
                      *[box(x - 60., x - 38., *sorted((s * 16., s * 60.)), z0 - 1., z1 + 1.) for s in (1, -1)], *[rod("z", 2., z0 - 1., z1 + 1., W.JACK["hook"][0], s * W.JACK["hook"][1]) for s in (1, -1)])
        for s in (1, -1):
            out = out.cut(rod("z", 10.4, z0 - 1., z1 + 1., x, s * y), box(x - 34.6, x - 8.7, s * y - 7.3, s * y + 7.3, z0 - 1., z1 + 1.))
        return solid(drilled(slots(out, z0, z1), base))
    if base == "strip":
        z0, z1 = W.SERVO_PLATE[0] - W.SHEET8, W.SERVO_PLATE[0]
        tongue = W.JACK["y"] - HEADS["nut5"][0] - .5                # it carries the front end of the plate between the two nuts
        out = box(W.PULLEY["x"] - 56., W.JACK["nut"] - 9., -14., 14., z0, z1).fuse(box(-210., W.JACK["front"] - 10., -tongue, tongue, z0, z1))
        return solid(slots(out.cut(box(W.PULLEY["x"] - 36., W.PULLEY["x"] + 28., -8., 8., z0 - 1., z1 + 1.)), z0, z1))
    if base == "yaw_servo":                                         # horn up, long side back
        item = turn(turn(servo().translate(cq.Vector(-P.SERVO_FACE, -P.AXIS_Y, 0)), (0, 1, 0), -90.), (0, 0, 1), 90.)
        return solid(item.translate(cq.Vector(W.PULLEY["x"], W.PULLEY["y"], W.SERVO_PLATE[0])))
    if base == "belt":
        return belt()
    if base == "tube30":
        h, w, z = W.FORE_TUBE["size"] / 2., W.FORE_TUBE["size"] / 2. - W.FORE_TUBE["wall"], W.FORE_TUBE["z"]
        return solid(drilled(box(-365., W.FORE_TUBE["front"], -h, h, z - h, z + h).cut(box(-366., 0., -w, w, z - w, z + w), box(-168., -138., -7., 7., z, z + 30.)), base))
    raise KeyError(name)


def turned(points, degrees_):
    c, s = cos(radians(degrees_)), sin(radians(degrees_))
    return [(c * u - s * v, s * u + c * v) for u, v in points]


def pinion(play=W.PLAY):
    """Small wheel of the pitch drive, steel. The first order has it in three sizes, wristparams.PLAYS."""
    line = [(u, v + W.AXIS) for u, v in turned(gear("pitch", True, play), 180. / W.TEETH["pitch"][1])]
    return solid(drilled(upright(line, *W.PINION[:2]).cut(*dowels(W.DOWEL[2] / 2., 0., 60.)), "pinion+1"))


def roll_pinion(play=W.PLAY):
    out = turn(extrude(gear("roll", True, play), *W.ROLL_PINION), (1, 0, 0), 180. / W.TEETH["roll"][1])
    return solid(drilled(out.translate(cq.Vector(0, P.ROLL_Y, 0)).cut(*horn_pins("x", 30., 60., P.ROLL_Y, 0.)), "roll_pinion+1"))


def pitch_wheel():
    """Teeth only where the pinion comes, KEEP. Slots for the tabs of the combs, which carry what friction does not."""
    y0, y1 = W.GEAR_Y
    a, b = W.KEEP
    whole = upright(gear("pitch"), y0, y1)
    fan = [(0., 0.)] + [(40. * cos(radians(a + (b - a) * i / 30.)), 40. * sin(radians(a + (b - a) * i / 30.))) for i in range(31)]
    out = whole.intersect(upright(fan, y0 - 1., y1 + 1.)).fuse(rod("y", 13.5, y0, y1, 0., 0.))
    holes = [upright([(u, v) for u, v in turned([(9.6, -4.), (16.6, -2.6 - 4.5), (16.6, 2.6 + 4.5), (9.6, 4.)], t)], y0 - 1., y1 + 1.) for t in (112., 150.)]
    air = W.TAB_AIR
    slot = [box(*sorted((s * (W.CORE - air), s * (W.HALF + air))), y0 - 1., y1 + 1., W.TAB[0] - air, W.TAB[1] + air) for s in (1, -1)]
    return solid(drilled(out.cut(*slot), "pitch_wheel+1"))


def arm():
    (y0, y1), w, u = W.ARM, W.ARM_WIDE, W.HEAD_WIDE
    top = W.CROSS[1][1] + 3.
    line = [(-w, 0.), (w, 0.), (w, 22.3), (u, 26.8), (u, top), (-u, top), (-u, 26.8), (-w, 22.3)]       # wider only above the coil of cable, which passes here when the hand points up
    out = rod("y", 18., y0, y1, 0., 0.).fuse(upright(line, y0, y1))
    cuts = [rod("y", .5 * (W.BALL[1] + W.GLUED), 0., 60., 0., 0.), rod("y", .5 * (W.NECK_BALL[1] + W.GLUED), 0., 60., 0., W.AXIS), box(-9., 9., 0., 60., W.AXIS + 21., W.AXIS + 31.)]
    (x, w), air = W.SLOTS, W.TAB_AIR
    for z0, z1 in W.CROSS:
        cuts += [box(s * x - w / 2. - air, s * x + w / 2. + air, 0., 60., z0 - air, z1 + air) for s in (1, -1)]
    return solid(drilled(out.cut(*cuts), "arm+1"))


def cheek(outer):
    """Two sheets on the outside of an arm. The inner one holds the last 3 mm of the neck bearing. The outer one carries the servo and stands .38 mm behind that bearing, on 'cheek_shim': hole for its horn, slot for the raised part of
    its case, open at the top."""
    (y0, y1), u = W.CHEEK[outer], W.HEAD_WIDE
    out = rod("y", u, y0, y1, 0., W.AXIS).fuse(box(-u, u, y0, y1, W.AXIS, W.CHEEK_TOP))
    if outer:
        cuts = [rod("y", 10.4, 0., 60., 0., W.AXIS), box(-7.3, 7.3, 0., 60., W.AXIS + 8.7, 90.)]
    else:
        cuts = [rod("y", .5 * (W.NECK_BALL[1] + W.GLUED), 0., 60., 0., W.AXIS), box(-9., 9., 0., 60., W.AXIS + 21., W.AXIS + 30.), rod("y", .5 * W.BALL[1] + .6, 0., 60., 0., 0.)]
    return solid(drilled(out.cut(*cuts), "cheek_out+1" if outer else "cheek_in+1"))


def cross(z0, z1):
    """Tabs into both arms. On each side a slot for an M5 that pulls the arm against the edge, and a pocket for its nut and the washer in front of it."""
    x, w = W.SLOTS
    out = box(-18., 18., -W.ARM[0], W.ARM[0], z0, z1).fuse(*[box(s * x - w / 2., s * x + w / 2., -W.ARM[1], W.ARM[1], z0, z1) for s in (1, -1)])
    cuts = [rod("z", .5 * (W.SPINDLE[0] + W.TUBE_AIR), z0 - 1., z1 + 1., 0., 0.)]
    for s in (1, -1):
        cuts += [box(-2.75, 2.75, *sorted((s * 14.5, s * 27.)), z0 - 1., z1 + 1.), box(-4.15, 4.15, *sorted((s * 15.4, s * 21.)), z0 - 1., z1 + 1.), box(-.5 * W.NUT_WASHER[0] - .2, .5 * W.NUT_WASHER[0] + .2, *sorted((s * 20.3, s * (20.4 + W.NUT_WASHER[1]))), z0 - 1., z1 + 1.)]
    return solid(out.cut(*cuts))


CLUTCH_Z = dict(hub=W.HUB_Z, lining_a=(W.HUB_Z[1], W.WEB_Z[0]), rim_low=(W.WEB_Z[0] - W.SHEET19, W.WEB_Z[0]), rim_web=W.WEB_Z, rim_high=(W.WEB_Z[1], W.WEB_Z[1] + W.SHEET8),
                rim_flange=(W.WEB_Z[1] + W.SHEET8, W.WEB_Z[1] + W.SHEET8 + W.DISC), lining_b=(W.WEB_Z[1], W.LID_Z[0]), lid=W.LID_Z)


def clutch(name):
    """The parts around the upper end of the spindle: a hub that is glued on it, a pulley of three toothed sheets and a flange glued to each other, two loose linings, one on each side of its middle sheet, a lid that
    six M3 with disc springs press on it."""
    k = W.CLUTCH
    if name.startswith("spring"):
        x, y = clutch_at()[int(name[6])]
        return bush("z", k["spring"][0], k["spring"][1], W.LID_Z[1], W.LID_Z[1] + k["stack"], x, y)
    z0, z1 = CLUTCH_Z[name]
    if name.startswith("rim"):
        hole = dict(rim_low=k["bore"], rim_web=k["inner"]).get(name, k["bore"] + .2)
        outside = rod("z", W.FLANGE, z0, z1, 0., 0.) if name == "rim_flange" else flat(rim(W.PULLEY["yaw"]), z0, z1)
        return solid(outside.cut(rod("z", hole, z0 - 1., z1 + 1., 0., 0.)))
    if name.startswith("lining"):
        return bush("z", 2. * k["outer"], 2. * k["inner"], z0, z1, 0., 0.)
    return solid(drilled(rod("z", k["hub"], z0, z1, 0., 0.).cut(rod("z", .5 * (W.SPINDLE[0] + W.TUBE_AIR), 100., 200., 0., 0.)), name))


def cage(upper):
    """The plate on the tube or the one under it: the seat of a yaw bearing, slots for the tabs of both sides, four M5 beside the tube. The upper one reaches back with two prongs for the screws of the servo plate."""
    k, air = W.CAGE, W.TAB_AIR
    (z0, z1), w = k["top" if upper else "low"], k["wide"]
    (a, b, half), (y0, y1) = k["window"], k["side"]
    out = rod("z", w, z0, z1, 0., 0.).fuse(box(k["back"], 0., -w, w, z0, z1))
    if upper:
        x0, x1, v0, v1 = k["prong"]
        out = out.fuse(box(x0, k["back"] + 1., -v1, v1, z0, z1)).cut(box(x0 - 1., x1, -v0, v0, z0 - 1., z1 + 1.))
    cuts = [rod("z", .5 * (W.YAW_BALL[upper][1] + W.GLUED), z0 - 1., z1 + 1., 0., 0.), box(a, b, -half, half, z0 - 1., z1 + 1.)]
    cuts += [box(p - air, q + air, *sorted((s * (y0 - air), s * (y1 + air))), z0 - 1., z1 + 1.) for p, q in k["tabs"] for s in (1, -1)]
    return solid(drilled(out.cut(*cuts), "cage_top" if upper else "cage_low"))


def cage_side():
    k = W.CAGE
    out = box(*k["long"], *k["side"], k["low"][1], k["top"][0]).fuse(*[box(p, q, *k["side"], k["low"][0] + .1, k["top"][1] - .1) for p, q in k["tabs"]]).cut(box(*k["hole"][:2], 0., 60., *k["hole"][2:]))
    return solid(drilled(out, "cage_side+1"))


def bridge():
    """Over the servo pulleys, on three spacers. The pins on which they turn are glued into it. Through the hole on the +y side the pin W.LOCK goes by hand."""
    x, y, (z0, z1), r = W.PULLEY["x"], W.PULLEY["y"], W.BRIDGE, .5 * (W.BALL608[0] + W.GLUED)
    line = [(-6.5, 6.), (-7.5, 34.), (-4., 36.), (6., 36.), (33.5, 26.5), (33.5, 14.5), (23., 14.), (11., 6.), (6.5, 4.), (6.5, 0.)]
    out = flat([(x + u, v) for u, v in line] + [(x + u, -v) for u, v in line[-2::-1]], z0, z1)
    out = out.cut(*[rod("z", r, z0 - 1., z1 + 1., x, s * y) for s in (1, -1)], *[rod("z", 5., z0 - 1., z1 + 1., x + 13.5, s * 22.) for s in (1, -1)], rod("z", W.LOCK["hole"] / 2., z0 - 1., z1 + 1., x, y - W.LOCK["at"]))
    return solid(drilled(out, "bridge"))


def lock():
    """The pin W.LOCK where it stands when somebody has dropped it in: on the disc of the servo pulley. It is no part of the wrist at work."""
    (d, long), z = W.LOCK["pin"], W.PULLEY_Z[1]
    return solid(rod("z", d / 2., z, z + long, W.PULLEY["x"], W.PULLEY["y"] - W.LOCK["at"]))


def slots(item, z0, z1):
    """Slots of 8 mm for the two M5, along the forearm."""
    return item.cut(*[box(x - 4., x + 4., -2.65, 2.65, z0 - 1., z1 + 1.).fuse(rod("z", 2.65, z0 - 1., z1 + 1., x - 4., 0.), rod("z", 2.65, z0 - 1., z1 + 1., x + 4., 0.)) for x in W.PLATE_BOLTS])


def nut_pockets(z0, z1):
    """What the two screws of the stop need in the servo plate: a pocket for each nut, whose rear edge takes the push, and a way for the thread in front of it and behind."""
    (w, tall), back = HEADS["nut5"], W.JACK["nut"]
    return [box(a, b, s * W.JACK["y"] - half, s * W.JACK["y"] + half, z0, z1) for s in (1, -1) for a, b, half in ((back, back + tall + .3, w + .15), (back - 9., 0., W.JACK["slot"]))]


def rim(n, x=0., y=0.):
    """Outline of a pulley HTD 5M: round gaps of 1.6 mm radius for teeth of 1.5."""
    r, a = n * W.PULLEY["pitch"] / (2. * pi), 1.6
    top, deep = r - .57, r - 1.02                                   # outside of the pulley, and where the middles of the round gaps lie
    edge = acos((deep**2 + a * a - top**2) / (2. * deep * a))  # where a gap meets the outside
    return [(x + deep * cos(t) - a * cos(t + w), y + deep * sin(t) - a * sin(t + w)) for k in range(n) for t in (2. * pi * k / n,) for w in [edge * (1. - i / 6.) for i in range(13)]]


def hull(circles):
    """Outline of a band round circles (x, y, radius)."""
    q = sorted({(cx + r * cos(k * pi / 90.), cy + r * sin(k * pi / 90.)) for cx, cy, r in circles for k in range(180)})
    def half(points):
        h = []
        for a in points:
            while len(h) > 1 and (h[-1][0] - h[-2][0]) * (a[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (a[0] - h[-2][0]) <= 0.:
                h.pop()
            h.append(a)
        return h[:-1]
    return half(q) + half(q[::-1])


def belt():
    """The belt without its teeth, tight round the three pulleys."""
    x, y, p = W.PULLEY["x"], W.PULLEY["y"], W.PULLEY["pitch"] / (2. * pi)
    line = lambda more: hull([(0., 0., W.PULLEY["yaw"] * p + more), (x, y, W.PULLEY["servo"] * p + more), (x, -y, W.PULLEY["servo"] * p + more)])
    return solid(flat(line(TOOTH[1]), *W.PULLEY["belt"]).cut(flat(line(-.4), 100., 200.)))


TOOTH = 2.63, 1.17                 # mm from the tips of the teeth of the belt to its cords, and from there to its back: 3.8 mm in all, HTD 5M


def loose_belt():
    """(mm of belt that it takes, solid) of the belt before it is tight: its teeth lie on the flange of the yaw pulley and on the tips of the servo pulleys, which stand W.FORWARD nearer to the spindle than later. All with .3 mm of air."""
    x, y, p = W.PULLEY["x"] + W.FORWARD, W.PULLEY["y"], W.PULLEY["pitch"] / (2. * pi)
    r, b = W.PULLEY["servo"] * p - .57 + .3, W.FLANGE + .3
    line = lambda more: hull([(0., 0., b + more), (x, y, r + more), (x, -y, r + more)])
    return belt_length(x, r + TOOTH[0], b + TOOTH[0]), solid(flat(line(sum(TOOTH)), *W.PULLEY["belt"]).cut(flat(line(0.), 100., 200.)))


def belt_length(x, r=W.PULLEY["servo"] * W.PULLEY["pitch"] / (2. * pi), b=W.PULLEY["yaw"] * W.PULLEY["pitch"] / (2. * pi)):
    """mm of a belt that lies tight when the servo shafts stand at x. r, b: radius of its cords at the servo pulleys and at the yaw pulley."""
    y = W.PULLEY["y"]
    d = sqrt(x * x + y * y)
    lean = asin(y / d) + asin((r - b) / d)
    return 2. * sqrt(d * d - (b - r)**2) + 2. * y + b * (pi - 2. * lean) + 2. * r * (pi / 2. + lean)


def cable(points, thick):
    """A round cable along a smooth line through the points, mm, as straight pieces of some 5 mm with a ball at each joint: a swept tube takes minutes to measure against."""
    line = cq.Edge.makeSpline([cq.Vector(*map(float, p)) for p in points])
    n = max(2, round(line.Length() / 5.))
    at = [line.positionAt(i / n) for i in range(n + 1)]
    pieces = [cq.Solid.makeCylinder(thick / 2., (b - a).Length, a, b - a) for a, b in zip(at, at[1:])]
    balls = [cq.Solid.makeSphere(thick / 2., p, cq.Vector(0, 0, 1), -90, 90, 360) for p in at[1:-1]]
    return solid(pieces[0].fuse(*pieces[1:], *balls))


def loop_at(deg=0):
    """The free loop at one angle of the pitch joint, in the frame of the yoke."""
    from . import loop
    return cable(loop.curve(deg)[::4], W.LOOP["thick"])


def rooms():
    """Air for the board, its plug and the cables, as solids: (name, solid)."""
    (a, y, z), (long, w, thick), (l, u, v), tall = W.BOARD["at"], W.BOARD["size"], W.BOARD["plug"], W.BOARD["tall"]
    (r0, r1), (x0, x1) = W.COIL["r"], W.COIL["x"]
    lead = 28.5
    return [("room_board", box(a + 6., a + long - 6., y + thick, y + thick + tall, z + 3., z + w - 3.).fuse(box(a + .5 * (long - u), a + .5 * (long + u), y + thick, y + thick + v, z + w - 3.1, z + w + l))),
            ("room_wire", box(-38., -31., 6.4, 9.8, -21., -12.)),
            # the four wires of the converter: from the plug forwards round the bar, between bar and bracket, to the tie on the mast
            ("room_data", cable([(a + .5 * long, y + thick + .5 * v, z + w + l - .5), (-32.4, 14.6, -5.2), (-29.6, 11.6, -3.6), (-26.2, 7.4, -4.4), (-24.6, 2.5, -5.8), (-24.6, -3., -7.), (-26.4, -8.4, -8.), (-30.2, -11.8, -8.8), (-35., -12.4, -9.6)], 3.2)),
            ("room_coil", rod("x", r1, x0, x1, 0., 0.).cut(rod("x", r0, x0 - 1., x1 + 1., 0., 0.))),
            ("room_lead", rod("x", 2., x1 - 3., P.WINDOW[0] + 3., 22., 26.).fuse(cq.Solid.makeSphere(2., cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), -90, 90, 360).translate(cq.Vector(x1 - 3., 22., 26.)))),
            ("room_bore", rod("z", 5.5, W.SWING + .5, W.SPINDLE_TOP - 9., 0., 0.)),
            ("room_loop", loop_at()),
            # the wires of the roll and jaw servos: from the coil over the edge of the spool, under the foot, past the bracket and up to the tie on the mast
            ("room_under", cable([(28.5, -18., -13.5), (27.5, -13., -20.), (25.4, -10.3, -26.), (21., -10.6, -29.4), (10., -13.5, -30.), (-2., -16.3, -31.), (-13., -17.5, -31.5), (-21., -16.6, -28.5), (-29., -14.2, -20.), (-35., -12.5, -12.5)], 3.9)),
            ("room_top", cable(top_cable(), W.LOOP["thick"]))]


def top_cable():
    """Points of the bundle from the bore of the spindle over the clutch and between the strands of the belt into the slot of the forearm tube. It bends back while it is still in the bore, which leaves it 4.5 mm."""
    r, low = 13., W.SPINDLE_TOP - 8.2
    bend = [(r * cos(radians(v)) - r, 0., low + r * sin(radians(v))) for v in (0., 20., 40., 60., 80., 90.)]
    return [(0., 0., low - 6.)] + bend + [(-30., 0., low + r - .8), (-70., 0., low + r - 5.5), (-105., 0., low + r - 11.), (-138., 0., low + r - 22.), (-155., 0., low + r - 31.), (-168., 0., low + r - 37.), (-190., 0., low + r - 40.)]


def placed(shift=0.):
    """Every body as (label, moves with, solid), the screws with their nuts. ``shift`` moves the foot and the palm along x. The leaves and the M3 of the cell bend then and stay out."""
    out = [(n, PARTS[like][0], build(n)) for n, like in names()]
    for f in fasteners():
        body, nuts = shape(f)
        out += [(f"screw {f['name']}", f["group"], body)] + [(f"nut {f['name']}", f["group"], s) for s in nuts]
    front, back = W.cell_x()
    out += [(n, "hub", bush("x", W.WASHER[1], 3.2, a, a + W.WASHER[0], 0., W.PULL_Z)) for n, a in (("washer_back", back - W.WASHER[0]), ("washer_front", front))]
    out += [(f"nut {n}", "hub", bush("x", 6.2, 3., a, b, 0., W.PULL_Z)) for n, a, b in cell_nuts()]
    out += [(f"washer_arm{i}", "yoke", bush("y", W.NUT_WASHER[0], W.HOLES[5.][0], *sorted((s * 20.4, s * (20.4 + W.NUT_WASHER[1]))), 0., .5 * sum(z))) for i, (s, z) in enumerate((s, z) for s in (1, -1) for z in W.CROSS)]
    if shift:
        out = [(n, g, s.translate(cq.Vector(shift, 0, 0)) if g in ("palm", "foot") else s) for n, g, s in out if g != "leaf" and n not in ("screw cell_top", "washer_back", "washer_front", "nut cell_nut")]
    return out


# --- putting it together ----------------------------------------------------------------------------------------------
# step: (steps that it builds on, {part, or everything of a step: the side it comes from, None for what lies there first}, screws that are tightened then, by the start of their names)
STEPS = {
    "sensor":  ((), {"cell": None, "washer_back": BACK, "screw cell_top": BACK, "washer_front": FRONT_, "nut cell_nut": FRONT_, "nut tongue_nut": FRONT_, "tongue": FRONT_}, ()),
    "stack":   ((), dict(clamp_rear=None, leaf_rear=FRONT_, bracket=BACK, comb_a=FRONT_, foot_a=FRONT_, crown=FRONT_, foot_b=FRONT_, tube=FRONT_, comb_b=FRONT_, foot_c=FRONT_, leaf_front=FRONT_, clamp_front=FRONT_, nutbar=FRONT_, front=FRONT_), ()),
    "head":    ((), dict(plate=None, bearing_rear=FRONT_, post0=FRONT_, post1=FRONT_, post2=FRONT_, post3=FRONT_, spool=FRONT_, roll_wheel=FRONT_, bearing_front=FRONT_, axle=FRONT_), ("post",)),
    "foot":    (("stack",), {"step head": FRONT_}, ("foot",)),
    "unit":    (("foot",), {"pad_a": BACK, "pad_b": BACK, "step sensor": BACK}, ("hub", "cell_low", "cell_top")),
    "board":   ((), dict(tray=None, board=LEFT), ("board",)),
    "tray":    (("unit",), {"step board": BACK}, ()),
    "side+1":  ((), {"cheek_out+1": None, "pitch_servo+1": LEFT}, ("pitch_case0+1", "pitch_case1+1", "pitch_case2+1", "pitch_set0+1", "pitch_set1+1", "pitch_set2+1", "pitch_set3+1", "pitch_mid+1")),
    "cheek+1": (("side+1",), {"cheek_shim+1": RIGHT, "cheek_in+1": RIGHT, "arm+1": RIGHT}, ("cheek0+1", "cheek1+1", "cheek2+1", "cheek3+1")),
    "gear+1":  (("cheek+1",), {"neck+1": RIGHT, "core_b+1": RIGHT, "core_a+1": RIGHT, "dowel_a+1": RIGHT, "dowel_b+1": RIGHT, "pinion+1": RIGHT, "ball+1": RIGHT}, ()),
    "side-1":  ((), {"cheek_out-1": None, "pitch_servo-1": RIGHT}, ("pitch_case0-1", "pitch_case1-1", "pitch_case2-1", "pitch_set0-1", "pitch_set1-1", "pitch_set2-1", "pitch_set3-1", "pitch_mid-1")),
    "cheek-1": (("side-1",), {"cheek_shim-1": LEFT, "cheek_in-1": LEFT, "arm-1": LEFT}, ("cheek0-1", "cheek1-1", "cheek2-1", "cheek3-1")),
    "gear-1":  (("cheek-1",), {"neck-1": LEFT, "core_b-1": LEFT, "core_a-1": LEFT, "dowel_a-1": LEFT, "dowel_b-1": LEFT, "pinion-1": LEFT, "ball-1": LEFT}, ()),
    "yoke":    ((), {"cross_low": None, "cross_high": None, "spindle": UP, "washer_arm0": DOWN, "washer_arm2": DOWN, "washer_arm1": UP, "washer_arm3": UP, "nut cross_low+1": DOWN, "nut cross_low-1": DOWN, "nut cross_high+1": UP, "nut cross_high-1": UP, "step gear+1": LEFT, "step gear-1": RIGHT}, ("cross",)),
    "wheels":  (("tray",), {"pitch_wheel+1": LEFT, "pitch_wheel-1": RIGHT}, ()),
    "hung":    (("wheels", "yoke"), {"shim+1": None, "shim-1": None, "ball_ring+1": None, "ball_ring-1": None, "ring+1": LEFT, "ring-1": RIGHT}, ("axis",)),
    "arm_end": ((), {"tube30": None, "cage_side+1": LEFT, "cage_side-1": RIGHT, "cage_low": DOWN, "cage_top": UP, "yaw_ball_low": DOWN, "yaw_ball_high": UP}, ("cage",)),
    "yaw":     (("arm_end",), {"yaw_shim": DOWN, "step yoke": DOWN, "pulley_ring": UP, "hub": UP}, ()),
    "rim":     ((), dict(rim_low=None, rim_web=UP, rim_high=UP, rim_flange=UP), ()),             # glued on the table, with the belt in its gaps while it sets. Then the belt comes off again, downwards
    "clutch":  (("yaw",), {"lining_a": UP, "step rim": UP, **{n: UP for n in ("lining_b", "lid", *(f"spring{i}" for i in range(W.CLUTCH["screws"])))}}, ("clutch",)),
    "servos":  ((), {"servo_plate": None, "yaw_servo+1": DOWN, "yaw_servo-1": DOWN}, ("yaw_case", "yaw_set", "pulley_mid")),
    "bridge":  ((), {"bridge": None, **{f"{n}{s}": DOWN for n in ("pulley_pin", "pulley_ball", "pulley_high", "pulley_low", "pulley_disc", "pulley_shim") for s in ("+1", "-1")}}, ()),
    "drive":   (("servos",), {**{f"stand{i}": UP for i in range(len(W.STAND["at"]))}, "step bridge": UP}, ("stand",)),
    "jacks":   ((), {"screw jack0": None, "nut jack0": None, "screw jack1": None, "nut jack1": None}, ()),          # each nut is turned onto its screw before both are laid on the tube
    "belt":    (("clutch",), {"strip": UP, "step drive": UP, "belt": UP, "step jacks": UP}, ("jack", "plate")),        # export.loop_on(): the plate stands W.FORWARD too far forward until the belt lies over flange and bridge
    "horn+1":  ((), {}, ("roll_set0+1", "roll_set1+1", "roll_set2+1", "roll_set3+1")),
    "horn-1":  ((), {}, ("roll_set0-1", "roll_set1-1", "roll_set2-1", "roll_set3-1")),
    "palm+1":  (("horn+1",), {"disc+1": BACK, "roll_pinion+1": BACK}, ("roll_mid+1",)),
    "palm-1":  (("horn-1",), {"disc-1": BACK, "roll_pinion-1": BACK}, ("roll_mid-1",))}


def paths():
    """{name: (its own solids, the room that head, key or spanner need to get there)}"""
    out = {}
    for f in fasteners():
        at, way, r = cq.Vector(*f["seat"]), cq.Vector(*f["way"]), HEADS[f["head"]][0]
        if f["head"] == "hex5":                                     # no spanner is needed there: room for a fingertip of 18 mm on the head, from above down to the tube
            (wide, _), (x, y, _) = SPANNER[5.], f["seat"]
            out[f["name"]] = ((f"screw {f['name']}", f"nut {f['name']}"), box(x, x + W.JACK["head"], y - wide / 2., y + wide / 2., W.SERVO_PLATE[0] - W.SHEET8 + .1, KEY + W.SERVO_PLATE[1]))
            continue
        out[f["name"]] = ((f"screw {f['name']}", f"nut {f['name']}"), cq.Solid.makeCylinder(r, KEY, at, way * -1.))
    wide, thick = SPANNER[3.]
    for name, a, b in cell_nuts():                                  # the spanner comes from the side, where the pitch wheel sits later
        x0, x1 = (b - thick, b) if name == "tongue_nut" else (a, a + thick)
        out["cell_top " + name] = ((f"nut {name}", "screw cell_top"), box(x0, x1, -4., KEY, W.PULL_Z - wide / 2., W.PULL_Z + wide / 2.))
    return out


SCREWS = (                  # (names in fasteners(), screw, strength class, N m, what it holds). The loads are calculated with these classes and torques: cell.CLAMP, yoke.py. "touch": by finger until it touches, see BY_HAND
    (("hub", "foot"), "M5x40 socket head ISO 4762", "12.9", "10", "stack of the sensor unit"),
    (("cell_low",), "M5x30 socket head ISO 4762", "10.9", "8", "lower end of the bar: its head in the counterbore of 'bracket', through both pads and all of the thread in the bar. The tip stands 1.7 mm out behind"),
    (("cell_top",), "M3x30 button head ISO 7380", "10.9", "1.2, both nuts", "upper end of the bar"),
    (("post",), "M4x30 countersunk ISO 10642", "10.9", "3.4", "spacers of the axle. Not 4.5: a flat head holds less than a cylinder head"),
    (("axis",), "M6x80 socket head ISO 4762", "10.9", "7", "pitch axis"),
    (("roll_mid",), "M3x14 button head ISO 7380", "10.9", "1.2", "roll pinions on their servos"),
    (("pitch_mid", "pulley_mid"), "M3x6 button head ISO 7380", "10.9", "1.2", "metal horns of the pitch and yaw servos on their shafts, nothing else"),
    (("cheek",), "M3x12 button head ISO 7380", "10.9", "1.2", "cheeks of the pitch servos, into the arm"),
    (("cross",), "M5x16 socket head ISO 4762", "8.8 or higher", "3, not more", "arms on the cross plates, a ring 5.3 x 10 x 1 under each nut. More bends the edge of the sheet"),
    (("cage0", "cage1"), "M5x40 socket head ISO 4762", "8.8 or higher", "2.5, not more", "cage beside the tube, from below into 'cage_top'"),
    (("cage_pin",), "M5x45 socket head ISO 4762, lock nut", "8.8 or higher", "touch + .35", "pin through cage and tube. It carries a push along the forearm, more torque presses the tube flat"),
    (("jack",), "M5x80 hexagon head ISO 4017 or DIN 933", "8.8 or higher", "touch", "stop of the servo plate. Thread up to the head. The pull of the belt loads them"),
    (("plate",), "M5x45 socket head ISO 4762, lock nut", "8.8 or higher", "touch + 1.5", "servo plate on the tube. More bends its walls of 2 mm"),
    (("stand",), "M5x20 button head ISO 7380", "10.9", "3", "bridge over the servo pulleys, from below into 'bridge'"),
    (("clutch",), "M3x12 button head ISO 7380", "10.9", "by the trial", "clutch: a quarter of a turn past touch to begin with, then by the trial CLUTCH. Four disc springs under each"),
    (("roll_set",), "M3x12 set screw, flat point ISO 4026", "45H", "by hand", "horns of the roll servos, 8 mm stand out"),
    (("pitch_set",), "M3x8 set screw, flat point ISO 4026", "45H", "by hand", "horns of the pitch servos, 4 mm stand out"),
    (("yaw_set",), "M3x6 set screw, flat point ISO 4026", "45H", "by hand", "horns of the yaw servos, 3 mm stand out"),
    (("pitch_case",), "2x8 self-tapping, countersunk", "any", "by hand", "cases of the pitch servos"),
    (("yaw_case",), "2x6 self-tapping, countersunk", "any", "by hand", "cases of the yaw servos"),
    (("board",), "M2.5x6 button head", "any", "by hand", "converter board"))


def screw_list():
    """The lines of SCREWS with the number of each for one wrist. A screw that is in no line or in two, or whose length is not that of the drawing, is a KeyError."""
    out, left = [], fasteners()
    for names_, what, strong, torque, where in SCREWS:
        mine = [f for f in left if f["name"].startswith(names_)]
        size, long = (float(v) for v in what.split()[0].lstrip("M").split("x"))
        if not mine or any((f["d"], f["long"]) != (size, long) for f in mine):
            raise KeyError(what)
        left = [f for f in left if f not in mine]
        out.append((len(mine), what, strong, torque, where))
    if left:
        raise KeyError([f["name"] for f in left])
    return out


# --- what may be tried --------------------------------------------------------------------------------------------------
GRADE = {
    "try": "may be built once as a trial on the bench, after the owner has read the drawings: calculated, drawn, every screw has a way",
    "idea": "still a concept: something in the list beside it is unknown and nobody should buy it yet",
    "unit": ("try", "axle, bearings, leaves, cell, sheets and roll wheel. FIRST: the shop's answers and the first order below, then the bench trials SCALE, BEND and ZERO of cell.py, before any palm goes on"),
    "roll drive": ("try", "wheel and pinions, aluminium of .190 and .250. FIRST: mesh by hand on the bench, then an hour of turning under 1.5 N m. Nobody knows how fast laser-cut aluminium teeth wear"),
    "pitch drive": ("try", "the teeth push on a bearing of their own now and not on the shaft of the servo. FIRST: the trial PITCH, one side alone: it has to show that the shaft feels nothing from the side and how fast the teeth wear. There is no brake: without power the hand falls, see WITHOUT POWER"),
    "yoke": ("try", "arms, cross plates and spindle. It clears the cage by {under:.1f} mm in every direction of the yaw joint, of which a crash takes {lean:.1f}. FIRST: the trial GLUE, a glued spindle joint loaded with 71 N m across it, what the calculation has at 1.5 times the largest load, then with 77, all that the palm holds"),
    "yaw joint": ("try", "metal cage, clutch in the yaw pulley, servo pulleys held on both sides. ONE ROW DOES NOT HOLD: the springs press the linings of the clutch with {press:.1f} MPa, and the table that gives their friction allows .83 for such a lining and .55 for another woven one. Other makers allow 1.4, 1.7 and 3. "
                  "All other rows hold, by calculation. FIRST: the trial CLUTCH, nothing else can settle this. Buy nothing of the yaw joint beyond that trial before it has passed. Everything behind the clutch counts on its letting go below {behind:.1f} N m. The cover of the belt is not drawn"),
    "cables": ("try", "coil at the roll joint, free loop at the pitch axis, bore of the spindle. FIRST: the trial CABLE. With the hand straight down the loop bends to {tight:.0f} mm, {times:.1f} times the thickest wire: less than makers usually ask for")}


# --- files ---------------------------------------------------------------------------------------------------------------
def sheet_parts():
    """{part: (material, how many for one wrist)} of everything that a laser cuts."""
    return {n: (p[2], p[3]) for n, p in PARTS.items() if "sheet" in p[2] or "spring" in p[2]}


def small_holes():
    """{sheet part: (thickness, round holes smaller than that)} in mm. Two pages of the shop disagree on them: one asks for the thickness of the sheet, another for half of it."""
    out = {}
    for name in sheet_parts():
        s = build(name)
        b = s.BoundingBox()
        thick = min(b.xlen, b.ylen, b.zlen)
        found = sorted({round(2. * e.radius(), 1) for e in s.Edges() if e.geomType() == "CIRCLE" and e.IsClosed() and 2. * e.radius() < thick - .01})
        if found:
            out[name] = round(thick, 2), found
    return out


def footprint(s):
    """(thickness, smaller side, larger side) in mm of a flat piece."""
    b = s.BoundingBox()
    return tuple(sorted((b.xlen, b.ylen, b.zlen)))


def too_small():
    """{sheet part: (its two sides, the smallest that the shop cuts from this sheet)} in mm: has to be empty. It has nothing in it either for a sheet that the shop does not have: KeyError then."""
    out = {}
    for name, (sheet, _) in sheet_parts().items():
        key = sheet_name(name)
        least, sides = sorted(v * W.INCH for v in W.SMALLEST[key]), footprint(build(name))[1:]
        if any(a < b - 1e-6 for a, b in zip(sides, least)):
            out[name] = sides, tuple(least)
    return out


def sheet_name(part):
    """Alloy and thickness of a sheet part as the shop names them, a key of W.SMALLEST."""
    material, sheet = PARTS[part][1], PARTS[part][2]
    return f"{W.ALLOY[material]} {sheet.split()[0]}"


def webs():
    """{file: (thickness, the thinnest strip that stays between two holes or between a hole and the edge)} in mm, where that is less than twice the thickness: what the shop advises against."""
    out = {}
    for name, s in cut_files().items():
        face, thick = max(s.Faces(), key=lambda f: f.Area() if f.geomType() == "PLANE" else 0.), footprint(s)[0]
        rims = face.Wires()
        thin = min((a.distance(b) for i, a in enumerate(rims) for b in rims[i + 1:]), default=1e3)
        if thin < 2. * thick - .005:
            out[name] = round(thick, 2), round(thin, 2)
    return out


def cut_files():
    """{file: solid} of what the laser cuts: the sheet parts, and each pinion in the sizes of W.PLAYS."""
    out = {n: layer(n) if n == "bracket" else build(n) for n in sheet_parts()}
    for n, make in (("pinion", pinion), ("roll_pinion", roll_pinion)):
        out.update({f"{n}_{word}": make(play) for word, play in zip(("fatter", "fattest"), W.PLAYS[1:])})
    return out


FIRST = "pinion", "pinion_fatter", "pinion_fattest", "roll_pinion", "roll_pinion_fatter", "roll_pinion_fattest", "pitch_wheel", "roll_wheel", "plate", "arm", "cheek_in", "cheek_out", "cheek_shim", "ball_ring", "pulley_shim", "core_a", "cross_low", "hub", "rim_low", "rim_web", "rim_high", "rim_flange", "lid"         # one of each, before the rest is ordered
BY_HAND = """  threads      three M5 in 'nutbar' and one M3 in 'tongue': the shop cuts threads only into pieces of 25.4 x 38.1 mm or more, and both are smaller. 'plate' is just large enough for its three M5 and
               four M4, if the shop has nothing against their distance from the edge, which its page does not name. Else those by hand as well. The others are in pieces that are large enough: four M3 in each 'arm', four M5
               in 'cage_top', three M5 in 'bridge', six M3 in 'hub'
  bearings     the seats in 'plate', 'roll_wheel', 'arm', the cheeks, the cage and the servo pulleys are drawn {glued} mm wider than the bearing and filled with retaining compound. Put the axle through both 6801 while it sets,
               and the spindle through both 6904: the axle aligns them, not the seats. If a bearing does not go in, the shop means its .127 mm for each edge: open the seat with emery cloth on a round stick until it falls in
  spindle      cut the tube to {tube:.0f} mm and square, round both its edges inside by {edge:g} mm: the cable moves over the lower one and is pulled in over the upper one. Use emery cloth on it until it slides into both yaw bearings. Its holes in the cross plates and in the hub of the yaw
               pulley are {air} mm wider: epoxy, 24 hours, both cross plates screwed to both arms while it sets
  tabs         the slots in arms, pitch wheels and cage have {tab} mm of air on each side. File a tab that does not go in. Epoxy fills the rest when everything stands in line. The cage needs no glue to hold
  neck bearing push the 3804 in from the side of the pinion until it stands on the thin ring 'cheek_shim', which touches its outer ring only. Try it dry first: press it on the ring and turn its inner ring with a finger. It has to turn as
               freely as in the hand. If it scrapes, the sheet is not flat or a screw head stands out: a second ring, never pressing harder
  pitch pinion the neck is glued in place, with everything in line: two sheets 'core_a' into the inner ring of the 3804, two pins 3 x 16 through both and the pinion, a drop of epoxy on the four set screws of the horn. Nothing may be pressed or
               pulled straight: the bearing says where the pinion turns, the horn follows. Turn the horn once round before the glue sets: a pinion that moves sideways bends the shaft at every turn
  countersinks four of 90 degrees in the front of 'roll_wheel', three in each 'cheek_out' and six in 'servo_plate', only until the heads are flush: wider ones in the wheel reach the seat of the bearing. In front of one head in the cheek the neck bearing turns
               {thin:.2f} mm away, in front of one in 'servo_plate' the servo pulley, {under:.1f} mm away. Lay a steel rule over them: no light under it
  counterbore  one in the front of 'bracket', round the lowest hole, for the head of the M5 that holds the bar: with a counterbore cutter for M5, {sink[0]:.0f} mm wide, whose pilot runs in the hole, {sink[1]:.2f} mm deep, not deeper than {deep:.2f}:
               the {left:.1f} mm that stay carry the head. Its floor has to be flat and square, else the screw bends. The side of the pads stays as the shop cut it, free of burr: the seat of the sensor
  clutch       glue the four sheets of the rim to each other on the table, the gaps for the belt in line: lay the belt in while it sets, then take it off again. Hub on the spindle with epoxy, no glue on the bearing below. Adhesive tape of PTFE,
               .1 mm thick, round the edge of the hub, as many layers as go into the bore of the rim without pressing, two or three: the rim may not move sideways by more than .1 mm and has to turn by hand. Cut two rings of lining
               {ring[0]:.1f} mm outside and {ring[1]:.1f} inside from a sheet {ring[2]} mm thick. They lie loose, one below and one above the middle sheet of the rim, no glue on them. Everything that rubs has to be free of grease and of glue. The six
               screws go into the hub, four disc springs under each, two side by side and two more the other way round. This is the only part that is set by a trial and not by a torque: CLUTCH. Then a stripe of paint across lid and
               flange, thin and in a colour that is seen
  servo ring   'pulley_shim' lies on the horn of each yaw servo, under the disc. It keeps the disc {under:.1f} mm over the plate. When the bridge is screwed down a strip of paper .2 mm thick has to go under the disc all the way round, at every
               angle of the pulley. If it does not, a second ring, and one more of .3 mm on each spacer of the bridge
  servo pulley two toothed sheets and the disc glued to each other round the 608, the gaps in line. The pin 8 x 14 glued into the bridge. The disc goes over the set screws of the horn with a drop of epoxy, last, when the bridge is screwed down:
               pin and bearing say where the pulley turns. Before that turn both servos to the middle of their travel, and put the lock pin through 'bridge' into the hole of the pulley on that side: there it has to stand in the middle
  lock pin     3 x {pin:.0f} mm with a red ribbon as long as a hand. It is a tool: it goes through the hole in 'bridge' into the servo pulley beneath, ONLY with the power off, and holds the belt while the clutch is turned back. With the pin in, the
               servos pull at it: take it out first, then power
  set screws   four in the metal horn of every servo, BEFORE anything goes on it: roll M3x12, 8 mm stand out of the horn, pitch M3x8, 4 mm, yaw M3x6, 3 mm. The rest, 3 to 4 mm, is in the thread of the horn: measure
               how thick your horn is first, the drawing says 4.5 mm. Thread locker into the horn, none on plastic
  lock nuts    a lock nut with a nylon ring takes up to .8 N m to turn before it holds anything. So: turn it until it just touches, read what it needs to turn there, and add the number behind "touch +" to that
  servo plate  the head of each long hexagon screw stands against the cage, its nut lies in the pocket of the plate with its round face to the back, where it pushes on the edge of the plate. No spanner fits there and none is needed: hook a cord through the two holes near
               the rear end of the plate, pull the plate back with a scale until it reads {pull:.0f} N (12 kg), turn both heads with the fingers until they touch the cage, let go. {sag[0]:.0f} N in the middle of a long
               strand then push it in by {sag[1]:.0f} mm. Then the two upright M5, then a drop of thread locker on both long nuts. Turn the hand all the way round and look at it again
  distance     beside each pitch wheel first the small ring 'ball_ring' against the bearing: it stays on the inner ring, a wide one would rub on the seal. Then rings of 9 x 15 mm, .1, .2, .5 and 1 mm: as many as go in without pressing. Sheets
               and glue make the room .5 to 1.5 mm for all of them together
  axle         cut to {axle:.0f} mm
  cable        pull it through the spindle before its plugs are on. Two 20 AWG wires with the finest strands there are, silicone, not more than 1.9 mm thick, the data wire and the four of the converter, loose beside each other, no sleeve. The four go
               from the plug on top of the converter forwards round the bar, between bar and bracket, and may not press on the bar. Two
               cable ties round the mast of 'tray', then {loop:.0f} mm free to the lower end of the spindle, measured with the hand level, then a tie in the slot of the forearm tube. Spiral, tape or a tight tie makes it stiff
  edges        every sheet that a leaf lies on has to be free of burr"""


def outline(s):
    """A flat part as its middle section, turned into the plane of the drawing."""
    b = s.BoundingBox()
    if b.ylen < min(b.xlen, b.zlen):                                # lies across the pitch axis
        s = turn(s, (1, 0, 0), 90.)
    elif b.xlen < min(b.ylen, b.zlen):                              # across the roll axis
        s = turn(turn(s, (0, 1, 0), 90.), (0, 0, 1), 90.)
    b = s.BoundingBox()
    return cq.Workplane("XY", origin=(0, 0, .5 * (b.zmin + b.zmax))).add(s).section(), b


PAGE = """WRIST, NOT RELEASED. This page and this folder are NOT part of the coupon plates of the hand. Print nothing of it before STATUS.md says so.

Nothing of this wrist has been printed, built, bought or measured. Everything is calculated. The coupon plates of the hand lie in another folder with a page of their own.

GRADES
{grades}

PRINTED PARTS, PETG, 0.4 mm nozzle, 0.2 mm layers, 4 walls. Each plate fits a 256 x 256 mm bed with the corner of 18 x 28 mm and 15 mm along the front kept free.
{printed}

SHEET PARTS, one DXF file each, mm. The number behind it is for ONE wrist. Order nothing yet.
The alloy counts. All these sheets are on the pages of sendcutsend.com, read on 27 December 2026, and every piece is at least as large as the smallest that it cuts from that sheet. In .090 it has no 6061, only
5052: 'disc' is of that, because disc and pinion together have to be 8.6 mm thick. Another sheet there, or none, and the roll wheel does not stand in line with its pinions.
ASK THE SHOP FIRST, before any order:
  1. Holes smaller than the sheet is thick. Its pages disagree: one asks for the thickness, another for half of it. In .250 inch sheet, 6.35 mm, there are:
{holes}
  2. Gaps between teeth, open to the outside: {gaps}
  3. Does +-.005 inch mean a width, or each edge? Seats and teeth are drawn for a width.
  4. Threads M4 and M5 in 'plate', 34.8 x 38.2 mm, with holes 5 to 6 mm from the edge.
  5. Thin strips between two holes, or between a hole and the edge. It advises twice the thickness of the sheet, and for 7075 that against cracks. Thinner than that are, in mm, with the thickness behind it:
     {webs}
  6. The smallest pieces. They are at its limit or just above it, by less than 1 mm:
{least}
FIRST ORDER, one of each, before the rest: {first}. They show whether the seats fit and which pinion is the right one: the tightest that still turns
freely with its wheel at {pitch:.0f} mm (pitch) and {roll:.0f} mm (roll) from middle to middle stays, the others are waste.
All pieces of foot and hub that are .250 thick have to come from one sheet: that is what keeps the two leaves parallel.
{sheets}

BY HAND AFTERWARDS. Without this nothing goes together:
{hand}

SCREWS OF ONE WRIST. The strength class counts, it is stamped on the head: the calculation is done with it. NEVER stainless steel, A2 and A4 are far weaker. Torque in N m.
{screws}

ORDER OF THE TRIALS, the cheapest risk first. Each one says what it has to show and when to stop. Whoever stops writes down what was seen; the drawing changes before the next trial. Money is a guess, for what has to be bought new
for that trial. Loads are hung or pulled with a luggage scale, nobody stands under them or in line with a cord, glasses on.
{trials}

PUTTING IT TOGETHER, in this order. Torque and class of every screw: the list above.
{steps}
In step unit the M3 of the bar comes last: turn it until its head just touches the bar, tighten the nut at the bar, then the one at the tongue, before the pitch wheels cover them.
In the steps gear the pinion is glued to its neck: BY HAND AFTERWARDS, pitch pinion.
In step rim the four sheets are glued on the table. In step clutch the clutch is set, while nothing of the servo side is there yet: hang the belt over the flange into its teeth, clamp its strands between the two boards, hold the yoke, and do
as in the trial CLUTCH. Then the belt comes off again. A key reaches the six screws later too, from above.
In step belt the servo plate stands {forward:.0f} mm too far forward at first, without the two long screws. The belt comes from above as a closed loop: down over the bridge into the teeth of both servo pulleys, then over the flange into those of the
yaw pulley. There it needs {need:.0f} of its {long:.0f} mm. Then the plate goes back until the belt is tight, and the two long screws are laid in from above with their nuts on: BY HAND AFTERWARDS, servo plate.
In step yaw the tops of the arms pass {under:.1f} mm under the cage. By calculation a crash lets them come up by up to {lean:.2f} mm: bearings, play and bending of the spindle. Turn the hand all the way round by hand before a belt goes on:
nothing may touch, and a strip of cardboard of 2 mm has to go through everywhere.
The cable goes through the spindle after step belt, from above, between the strands of the belt, and then through the slot into the forearm tube. Before that the closed belt would have to be threaded over it.

WITHOUT POWER THE HAND FALLS. There is no brake in this wrist. Calculated with the friction that somebody else measured on such servos without power, the hand pointing forward:
{falls}
The rest of the arm loses its power too and comes down as well: that is not in these numbers. So: nobody keeps a hand, a face or a cable under a raised hand; switch off only when the hand hangs down or lies on
something; what it carries falls with it, so nothing hot, sharp or full in the first trials. The hand can be turned by pushing it, so it can be moved off somebody without power.

WHEN THE CLUTCH HAS SLIPPED the hand points aside and the program does not know: nothing in it looks for that. The stripe of paint on the yaw pulley is broken then. Turning the hand does not turn it back: without power the belt and the servos
come along at {free:.1f} N m, and the clutch holds {low:g} and more. The belt has to be held. So:
  1. Lay hand and forearm on something that carries them, because without power everything falls. Then power off, and the plug out.
  2. Put the lock pin upright into the hole of 'bridge', it stands on the servo pulley beneath. Press it down lightly and turn the hand slowly to and fro until it drops in by {drops:.0f} mm. That is where the servos stand in the middle.
  3. Somebody holds the forearm. Push the hand sideways at its body, 120 mm in front of the spindle, with both hands and not at the fingers. By calculation the clutch lets go at {push[0]:.0f} to {push[1]:.0f} N there. Turn until the stripe is whole. If it does not move at
     {push[1]:.0f} N, stop pushing: loosen the six M3 by one turn each, turn the hand until the stripe is whole, and do the trial CLUTCH again.
  4. PULL THE PIN OUT. Turn the hand once to both sides: it has to go easily. Only then power.
  5. Look for dust of the lining. If the clutch slipped in work without a knock, it is worn or greasy: do the trial CLUTCH again.
"""

TRIALS = """   1. HORN, nothing to buy. Measure one servo of the bag: thickness of the metal horn, 4.5 mm in the drawing, at least 3.5; its four M3 on a circle of 14 mm; how far its face stands in front of the case, 3.2 mm in the drawing: under 3.1
      take two of the thin rings under each servo pulley, over 3.4 one more ring on each spacer of the bridge, over 3.7 STOP, there the horn meets the neck of the pitch pinion; and with a needle against its rim how far it runs out in one turn. STOP over .1 mm: neck and pulley are glued to
      that horn, and what it runs out bends the shaft.
   2. FRICTION, nothing to buy. The same servo without power, a lever of 100 mm on its horn: hang weights on it until it turns. The numbers under WITHOUT POWER count on .15 to .2 N m, 150 to 200 g. Less, and an empty hand falls too.
   3. CABLE, about 15 dollars. The bare bundle through a piece of 14 mm tube, a tie on a stick 39 mm behind and 10 mm below a nail, {loop:.0f} mm free between them: nod the stick from 20 degrees up to 103 down, 10,000 times, a servo can do
      it. It has to show that no strand breaks (resistance of each wire at rest and while it moves), no kink stays, and nothing touches. STOP and take a longer loop or thinner wires.
   4. SHOP, nothing to buy. The questions under ASK THE SHOP FIRST. Then the FIRST ORDER, about 140 dollars, one of each.
   5. SEATS AND TEETH. Every bearing falls or slides into its seat, every tab into its slot, one pinion turns with its wheel without a tight place and with less than .3 mm of play at the rim. Lay cheeks and servo plate on
      glass: the thin rings leave .38 mm beside what turns, so a sheet that is bent by more than .2 mm over its length is flattened or thrown away. The 3804 pressed on 'cheek_shim' over 'cheek_out' with its screws in: it turns freely. STOP if two
      of the five seats need more than emery cloth.
   6. CLUTCH, about 45 dollars: lining, tape, disc springs, a piece of the 20 mm tube. The one row of the calculation that does not hold: the springs press the linings with {press[0]:.1f} MPa if their friction is .30, with {press[1]:.1f} if it is .45, and the
      table with that friction allows .83, for another woven lining only .55. The hub glued on the tube, 'cross_low' glued on its other end and held in a vise. The belt round the rim, both strands clamped between two boards of 300 mm. Pull the
      boards sideways with the scale, 250 mm from the middle: it has to let go between {low:.0f} and {high:.0f} N ({slip[0]:g} to {slip[1]:g} N m), turn without a jerk, and hold again. Set the screws, all six by the same angle. Measure the linings first. Then let it slip a full
      turn twenty times, wait a day, warm it to 50 degrees with a hair dryer, and try again each time. It may never let go under {stall:.1f} N m, what both servos can hold, nor stand over {slip[1]:g}. By
      calculation {settles:.2f} mm that linings and glue settle take it from the upper number to the lower one, so turn the screws again after the day. STOP if it still sinks on the second day, if a lining crumbles, cracks or has lost more than .03 mm, or if the
      springs lie flat before {slip[0]:g} N m are reached: another lining, or a wider clutch with 38 teeth and 31 at the servos and a belt of 725 mm, {wide:.2f} MPa, which has to be drawn first, or a torque limiter that is bought.
   7. GLUE. The same joint of tube and cross plates, screwed to both arms and to a beam. Pull at a lever until it feels {m[0]:.0f} N m across the tube, wait a minute, then {m[1]:.0f}, behind a board: it may crack. It has to show no crack, no
      sound, and no more than .1 mm that stays. Then {slip[1]:g} N m around the tube.
   8. SENSOR. The unit alone in a vise: the trials SCALE, BEND and ZERO, python -m hardware.hand.cell. It has to read a weight within 2 %, feel little of a bending, and come back to its zero after 343 N, then after 515.
   9. PITCH, about 60 dollars for the rest of one side. One arm, one servo, wheel and pinion, a lever of 200 mm on the wheel. With the needle on the horn: it may not go aside by more than .03 mm when the lever is loaded with
      {pitch:.1f} N m, all that one servo can hold. Then an hour back and forth under 2 N m at the servo, one drop of grease: the play may not grow by more than .05 mm, and the case screws may not have moved. STOP if the servo needs more current
      with the neck glued on than alone: something stands crooked.
  10. YAW, about 90 dollars. The cage on a piece of the forearm tube, both servos, belt, clutch, no hand. Hold the spindle: both servos against it for ten seconds, by current it has to be {stall:.1f} N m or less: no tooth of the belt may jump and the
      clutch may not slip. Then POWER OFF and the lock pin in: without it the lever turns the servos and the clutch never slips. Turn the spindle by a lever of 250 mm until the clutch lets go, by calculation at {low:.0f} to {lever:.0f} N, a little more
      than in trial 6 because the belt pulls the rim to one side. Over {lever:.0f} N STOP: belt and servo cases have only about a tenth left there. The belt may not jump here either, and the servo plate may not have moved. Pin out. With paper
      strips: nothing that turns touches what stands. Two hours of turning, 2 N m at each servo: no dust of the belt, no warm bearing.
  11. FALL. The whole wrist in a stand over foam, .6 kg of sand instead of the hand, the cable in its place. Power off with the hand forward, then with .5 kg more: how far and how fast it falls, against the table below. Nod and turn it through
      the whole travel by hand and listen: nothing touches, the cable does not pull tight.
  12. CRASH, last. The same with a cushion: push with 100, 200, 343 N along the hand. Then from the side at the tips, twice: first slowly with the power on, 53 N: the servos may give way, and the program has to see it. Then with the power off, the
      forearm and the hand held up by the stand, and the LOCK PIN IN, so that belt and servos can not go back: 53 N and at last 80 N. Now the clutch has to let go before anything else does, by calculation at {tips[0]:.0f} to {tips[1]:.0f} N at the
      tips. After each: turn everything by hand, read the zero of the sensor, look at the stripe on the clutch. Turn it back as the page says, pin out. What a sudden knock does with the power on is not calculated: it comes last, with a sack of
      1 kg of rice that swings against the tips from 10, then 20 cm. Only then the printed hand, and STATUS.md has to say so."""


def write(folder):
    """Everything for a trial build, in a folder that says what it is."""
    from . import export, loop, yoke
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "sheets").mkdir(exist_ok=True)
    (folder / "step").mkdir(exist_ok=True)
    (folder / "plates_wrist").mkdir(exist_ok=True)
    rows = []
    stocks = sheet_parts()
    for name, item in cut_files().items():
        flat_, b = outline(item)
        label = name.replace("+1", "")
        cq.exporters.export(flat_, str(folder / "sheets" / f"{label}.dxf"), exportType="DXF")
        _, count = stocks.get(name, ("", 0))
        stock = sheet_name(name if name in PARTS else name.split("_fat")[0] + "+1")
        rows.append(f"  {label:20} {count or '-'} x  {stock:24} {b.xlen:6.1f} x {b.ylen:5.1f} mm" + ("" if count else ", first order only"))
    for name in PARTS:
        export.write_step(build(name), folder / "step" / f"{name.replace('+1', '')}.step")
    export.write_step(cq.Compound.makeCompound([s for _, _, s in placed()]), folder / "step" / "whole.step")
    said = []
    for name, sheet in plates().items():
        cq.Compound.makeCompound([item for _, item, _ in sheet]).exportStl(str(folder / "plates_wrist" / f"{name}.stl"), export.TOLERANCE, export.ANGLE)
        full = any(n in SOLID for n, _, _ in sheet)
        export.picture(name + "  NOT RELEASED" + (", INFILL 100 % FOR EVERY PIECE" if full else ""), sheet, export.BED["size_mm"], export.BED["corner_mm"], export.BED["front_mm"], folder / "plates_wrist" / f"{name}.png", SUPPORTS, SOLID)
        hang = [n for n in dict.fromkeys(n for n, _, _ in sheet) if n in SUPPORTS]
        said.append(f"  {name}.stl: " + ", ".join(sorted({n for n, _, _ in sheet})) + (". Infill 100 %" if full else ". Infill 35 %") + (f". Supports from the build plate under {', '.join(hang)}" if hang else ". No supports"))
    words = {"try": "FIRST TRY", "idea": "CONCEPT"}
    loop_, lean, stall = loop.shapes(), max(yoke.leans(n)[1] for n in yoke.cell.CASES), 1e-3 * yoke.STALL
    tight = min(r for _, r, _ in loop_.values())
    _, area, springs, _ = yoke.clutch()
    press, most = (springs / area, springs / area * yoke.LINING[0] / yoke.LINING[1]), 1e-3 * yoke.lets_go()
    fill = dict(under=W.CAGE["low"][0] - W.CROSS[1][1] - 3., lean=lean, press=press[0], behind=most, tight=tight, times=tight / max(W.COIL["wires"]))
    grades = [f"  {w:10} {GRADE[k]}" for k, w in words.items() if k == "try" or any(g[0] == k for g in GRADE.values() if isinstance(g, tuple))] + [f"  {n:12} {words[g[0]]:10} {g[1].format(**fill)}" for n, g in GRADE.items() if isinstance(g, tuple)]
    falls = []
    for load in (0., .5, 1.):
        a, b = (yoke.falls(load, model) for model in ("m1", None))
        falls.append(f"  {'nothing' if not load else f'{load:g} kg'} between the pads: " + ("it may stay where it is, or sink when somebody touches it" if not a["stops_deg"] and not a["s"] else f"it sinks to about {a['stops_deg']:.0f} degrees" if a["stops_deg"] else
                     f"it hangs straight down after {a['s']:.1f} s, its tips at {a['speed']:.1f} m/s") + f". Without any friction, the worst there can be: down in {b['s']:.1f} s, tips at {b['speed']:.1f} m/s, {b['joules']:.1f} J")
    trials = TRIALS.format(press=press, wide=yoke.wider(), lever=most / .25, tips=(1e3 * W.SLIP[0] / P.TIP, 1e3 * most / P.TIP), settles=yoke.settles(), loop=W.LOOP["long"], low=W.SLIP[0] / .25, high=W.SLIP[1] / .25, slip=W.SLIP, stall=stall, m=[yoke.at_yaw(n)[0] for n in ("x 1.5", "palm")], pitch=W.STALL_NM * W.TEETH["pitch"][0] / W.TEETH["pitch"][1])
    steps = [f"  {i + 1:2}. {n:9} " + ("on " + " and ".join(base) + ": " if base else "") + ", ".join(comes) + ((". " if comes else "") + "Tighten " + ", ".join(tight) if tight else "") for i, (n, (base, comes, tight)) in enumerate(STEPS.items())]
    holes = [f"     {n.replace('+1', ''):12} " + ", ".join(f"{d:g}" for d in found) + " mm" for n, (thick, found) in small_holes().items() if thick > 6.]
    gaps_ = [f"{teeth.root(z, play, s * W.SHIFT[pair], W.CORNER[pair])[3]:.1f} mm wide at the bottom, '{n}' of {t} inch" for n, pair, z, s, t, play in (
        ("pinion", "pitch", W.TEETH["pitch"][1], 1., ".250", W.PLAY), ("pinion_fattest", "pitch", W.TEETH["pitch"][1], 1., ".250", W.PLAYS[-1]), ("pitch_wheel", "pitch", W.TEETH["pitch"][0], -1., ".250", W.PLAY),
        ("roll_wheel", "roll", W.TEETH["roll"][0], -1., ".190", W.PLAY), ("roll_pinion", "roll", W.TEETH["roll"][1], 1., ".250", W.PLAY))]
    thin = [f"{n.replace('+1', '')} {web:.2f} of {thick:.2f}" for n, (thick, web) in sorted(webs().items(), key=lambda v: v[1][1])]
    near = [f"     {n.replace('+1', ''):20} {a:.1f} x {b:.1f} mm, it asks for {c:.1f} x {d:.1f}" for n in stocks for (a, b), (c, d) in ((footprint(build(n))[1:], sorted(v * W.INCH for v in W.SMALLEST[sheet_name(n)])),) if min(a - c, b - d) < 1.]
    turned_ = [f"  {n:2} x {what:52} {strong:14} {torque:16} {where}" for n, what, strong, torque, where in screw_list()]
    hand = BY_HAND.format(thin=W.AIR, under=W.PULLEY_Z[0] - W.SERVO_PLATE[1], pin=W.LOCK["pin"][1], sag=W.SAG, glued=W.GLUED, tube=W.SPINDLE_TOP - W.CROSS[0][0], air=W.TUBE_AIR, tab=W.TAB_AIR, axle=P.AXLE_SEAT - W.AXLE_END, edge=W.SPINDLE_EDGE, sink=W.HEAD_SINK, deep=W.HEAD_SINK[1] + .15, left=W.SHEET4 - W.HEAD_SINK[1], pull=2. * yoke.TIGHT, loop=W.LOOP["long"], ring=(2. * W.CLUTCH["outer"], 2. * W.CLUTCH["inner"], W.CLUTCH["lining"]))
    (folder / "READ_ME_WRIST_NOT_RELEASED.txt").write_text(PAGE.format(
        grades="\n".join(grades), printed="\n".join(said), sheets="\n".join(rows), steps="\n".join(steps), holes="\n".join(holes), webs=";\n     ".join(", ".join(thin[i:i + 7]) for i in range(0, len(thin), 7)), least="\n".join(near), screws="\n".join(turned_), gaps="; ".join(gaps_), first=", ".join(FIRST), hand=hand,
        pitch=sum(W.TEETH["pitch"]) / 2., roll=sum(W.TEETH["roll"]) / 2., under=fill["under"], lean=lean, falls="\n".join(falls), trials=trials, forward=W.FORWARD, need=loose_belt()[0], long=W.PULLEY["long"], free=yoke.idle(), low=W.SLIP[0],
        drops=2. * W.SHEET19, push=(W.SLIP[0] / .12, most / .12)))
    pictures(folder)


def plates():
    """{plate: [(part, solid on the bed, brim)]} of the printed parts of ONE wrist."""
    from . import export
    (wide, _), (cx, cy), front = export.BED["size_mm"], export.BED["corner_mm"], export.BED["front_mm"]
    out = {}
    for plate, use in (("wrist_solid", SOLID), ("wrist_light", [n for n in PRINTED if n not in SOLID])):
        x, y, row, sheet = cx + 5., front + 5., 0., []
        for name in use:
            for _ in range(PARTS[name][3]):
                item = export.lay(build(name), PRINTED[name])
                b = item.BoundingBox()
                if x + b.xlen + 5. > wide:
                    x, y, row = cx + 5., y + row + 8., 0.
                sheet.append((name, item.translate(cq.Vector(x, y, 0)), 0))
                x, row = x + b.xlen + 8., max(row, b.ylen)
        out[plate] = sheet
    return out


def pictures(folder):
    """Views of the whole wrist, of the unit with the sensor from several sides, cut, taken apart, and of the printed parts."""
    from . import loop
    items = placed()
    room = [("room", s) for _, s in rooms()]
    paint = lambda pairs: [(COLOURS[g], s) for g, s in pairs]
    near = [(n, g, s) for n, g, s in items if g in ("palm", "foot", "leaf", "hub")]
    tone = lambda n, g: "cell" if n.startswith("washer") or "cell" in n else "servo" if "servo" in n else "print" if PARTS.get(dict(names()).get(n), (0, 0, ""))[2] == "printed" else "gear" if "wheel" in n or "pinion" in n else "screw" if n.startswith(("screw", "nut ")) else g
    show = lambda rows: paint([(tone(n, g), s) for n, g, s in rows])
    half = box(-400., 300., .01, 200., -200., 300.)
    cut = lambda rows: [(n, g, c) for n, g, c in ((n, g, s.intersect(half)) for n, g, s in rows) if c.Volume() > 1e-3]
    for name, turn_, lift in (("unit_back", -145., 22.), ("unit_front", -38., 22.), ("unit_below", -120., -30.)):
        draw(show(near), turn_, lift, folder / f"{name}.png", TITLE + name.replace("_", ", from the "))
    draw(show(cut(near)), -90., 0., folder / "unit_cut.png", TITLE + "unit cut in the middle")
    draw(show(cut(items)), -90., 0., folder / "whole_cut.png", TITLE + "whole wrist cut in the middle", 1900)
    for name, turn_, lift in (("whole_front", -35., 20.), ("whole_back", -145., 28.)):
        draw(show(items) + (paint(room) if "back" in name else []), turn_, lift, folder / f"{name}.png", TITLE + name.replace("_", ", from the ") + (", yellow is room for cables" if "back" in name else ""), 1900)
    away = dict(cell=-76, tongue=-66, pad_a=-52, pad_b=-60, bracket=-40, clamp_rear=-32, leaf_rear=-24, comb_a=-12, foot_a=-12, crown=0, foot_b=0, tube=0, comb_b=12, foot_c=12, leaf_front=24, clamp_front=32, nutbar=40, front=34, plate=48, bearing_rear=60,
                post0=62, post1=62, post2=62, post3=62, spool=74, roll_wheel=92, bearing_front=102, axle=122)
    draw(show([(n, PARTS[dict(names())[n]][0], build(n).translate(cq.Vector(d, 0, 0))) for n, d in away.items()]), -58., 24., folder / "unit_apart.png", TITLE + "the unit taken apart along the roll axis", 1900)
    draw(paint([("print", s.translate(cq.Vector(*at))) for s, at in zip([build(n) for n in PRINTED], ((0, 0, 0), (0, 80, 60), (60, 60, -140), (60, 110, -95)))]), -50., 35., folder / "printed.png", TITLE + "the printed parts", 1500)
    # the yaw drive from above and from behind, the clutch and one servo pulley cut open, the pitch drive cut across
    top = [(n, g, s) for n, g, s in items if (g == "forearm" and n != "tube30") or n.startswith(("spindle", "hub", "rim", "lining", "lid", "spring", "screw clutch", "pulley_ring"))]
    draw(show(top) + [(COLOURS["leaf"], lock())], -140., 38., folder / "yaw_drive.png", TITLE + "yaw drive without the forearm tube. Red: the lock pin, a tool, in its place only while the clutch is turned back with the power off", 1900)
    draw(show(top), -130., -28., folder / "yaw_below.png", TITLE + "yaw drive from below, without the forearm tube", 1900)
    close = lambda rows, body: [(n, g, v) for n, g, v in ((n, g, s.intersect(body)) for n, g, s in rows) if v.Volume() > 1e-3]
    mix = lambda rows: [(TWO[i % len(TWO)] if tone(n, g) not in ("screw", "servo") else COLOURS[tone(n, g)], s) for i, (n, g, s) in enumerate(rows)]
    at = clutch_at()[0]
    draw(mix(close(items, turn(box(-40., 40., 0., 40., 92., 170.), (0, 0, 1), degrees(atan2(at[1], at[0]))))), degrees(atan2(at[1], at[0])) - 90., 0., folder / "clutch_cut.png", TITLE + "clutch, yaw bearings and cage, cut through two of its screws", 1700)
    x, y = W.PULLEY["x"], W.PULLEY["y"]
    draw(mix(close(items, box(x - 60., x + 60., -80., y, 95., 170.))), 90., 0., folder / "servo_pulley_cut.png", TITLE + "servo pulley between horn and bridge, cut through its axis", 1700)
    draw(mix(close(items, box(-60., 0., 0., 90., -30., 90.))), 0., 0., folder / "pitch_cut.png", TITLE + "one side of the pitch drive, cut across: wheel, pinion, neck in its bearing, horn, servo", 1700)
    # the loop at the pitch axis at three angles, seen from the side of the cable, the near arm and its servo left out
    away_ = [(n, g, s) for n, g, s in items if not n.endswith("-1") and "-1" not in n.split("_")[-1] and g != "leaf"]
    for deg in (20, 0, -103):
        real = min(loop.shapes(), key=lambda v: abs(v - deg))
        turned_ = [(n, g, s.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), -real) if g in ("foot", "hub", "palm") else s) for n, g, s in away_ if g in ("foot", "hub", "palm", "yoke") or n.startswith("cage")]
        draw(show(turned_) + [(COLOURS["room"], loop_at(real))], -70., 12., folder / f"loop_{'up' if deg > 0 else 'level' if not deg else 'down'}.png", TITLE + f"cable at the pitch axis, hand at {real} degrees", 1300)
    from .cad import placed as hand
    for name in P.HANDS:
        whole = [("hand", s) for n, _, s in hand(name, 60.) if n != "palm.gears" and ".plug" not in n]
        draw(paint(whole) + show(items), -50., 25., folder / f"with_{name}.png", TITLE + f"with the {name} hand", 1900)


def main():
    ap = argparse.ArgumentParser(prog="hardware.hand.wristcad", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, required=True)
    folder = ap.parse_args().out / "WRIST_NOT_RELEASED"
    write(folder)
    print("written to", folder)


TITLE = "NOT RELEASED, nothing built: "
TWO = "#5b8fc9", "#e0b84c", "#7fae6b", "#c98a4b", "#8f7fb8", "#9aa5b1", "#d98880"           # neighbours in a cut drawing
COLOURS = dict(palm="#c98a4b", foot="#5b8fc9", leaf="#d9534f", cell="#3f9b57", hub="#9aa5b1", yoke="#7d93a8", forearm="#b9c0c8", servo="#5a5148", print="#e0b84c", gear="#8f7fb8", screw="#33383d", room="#f2e27a", hand="#e6ddd0")


def draw(items, turn, lift, path, title="", width=1500, scale=None):
    """A picture without a graphics card: parallel light, nearest surface wins. items: (colour, solid). The eye stands at ``turn`` degrees around z and ``lift`` above."""
    import numpy as np
    from PIL import Image, ImageColor, ImageDraw
    a, b = np.radians([turn, lift])
    out = np.array([np.cos(b) * np.cos(a), np.cos(b) * np.sin(a), np.sin(b)])       # towards the eye
    right = np.array([-np.sin(a), np.cos(a), 0.])
    view = np.array([right, np.cross(out, right), out])
    meshes = []
    for colour, item in items:
        v, f = item.tessellate(.08, .25)
        meshes.append((np.array(ImageColor.getrgb(colour), float), np.array([p.toTuple() for p in v]) @ view.T, np.array(f)))
    low, high = (g([g(v, 0) for _, v, _ in meshes], 0) for g in (np.min, np.max))
    k = scale or (width - 60.) / max(high[:2] - low[:2])
    w, h = (int(n) for n in (high[:2] - low[:2]) * k + 60.)
    depth, image = np.full((h, w), -1e9), np.full((h, w, 3), 255.)
    for colour, v, f in meshes:
        p = np.c_[(v[:, 0] - low[0]) * k + 30., (high[1] - v[:, 1]) * k + 30., v[:, 2]]
        for t in f:
            q = p[t]
            n = np.cross(v[t[1]] - v[t[0]], v[t[2]] - v[t[0]])
            size = np.linalg.norm(n)
            if size < 1e-12 or n[2] <= 0.:
                continue
            x0, y0 = np.maximum(np.floor(q[:, :2].min(0)).astype(int), 0)
            x1, y1 = np.ceil(q[:, :2].max(0)).astype(int) + 1
            x, y = np.meshgrid(np.arange(x0, min(x1, w)), np.arange(y0, min(y1, h)))
            d = (q[1, 1] - q[2, 1]) * (q[0, 0] - q[2, 0]) + (q[2, 0] - q[1, 0]) * (q[0, 1] - q[2, 1])
            if abs(d) < 1e-12 or not x.size:
                continue
            i = ((q[1, 1] - q[2, 1]) * (x - q[2, 0]) + (q[2, 0] - q[1, 0]) * (y - q[2, 1])) / d
            j = ((q[2, 1] - q[0, 1]) * (x - q[2, 0]) + (q[0, 0] - q[2, 0]) * (y - q[2, 1])) / d
            z = i * q[0, 2] + j * q[1, 2] + (1. - i - j) * q[2, 2]
            on = (i >= -1e-6) & (j >= -1e-6) & (i + j <= 1. + 1e-6) & (z > depth[y, x])
            depth[y[on], x[on]] = z[on]
            image[y[on], x[on]] = colour * (.45 + .55 * max(0., float(n @ [.35, .45, .82]) / size))
    edge = np.zeros((h, w), bool)                                   # dark lines where the depth jumps
    edge[1:] |= np.abs(np.diff(depth, axis=0)) > 1.2
    edge[:, 1:] |= np.abs(np.diff(depth, axis=1)) > 1.2
    image[edge] = 40.
    done = Image.fromarray(image.astype("uint8"))
    ImageDraw.Draw(done).text((8, 6), title, fill="#222222")
    done.save(path)


if __name__ == "__main__":
    main()
