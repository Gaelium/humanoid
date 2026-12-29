"""Write STEP, STL and hardware/hand/manifest.json from the CAD. Needs the CAD Python (CadQuery 2.6.1), not MuJoCo.

  cd <worktree>
  PYTHONDONTWRITEBYTECODE=1 PYTHONPATH= /path/to/cad/python -B -m hardware.hand.export --out <folder>
  ... --bed 256 256       also arrange print plates for a bed of that size, coupons first, with a labelled picture of each
  ... --check             build and compare with the committed manifest, write nothing
  ... --limits            build every hand with the numbers at the ends of what the page allows, write nothing (half an hour)
  ... --set NAME=VALUE    another number than in params.py, for a trial. Writes no manifest
  ... --design            a number that is not on the page was changed on purpose. Without this the export refuses to begin

STEP files are in the assembly frame, STL files lie on their print side at z = 0. Neither is tracked by git:
the generator and the manifest are. The manifest is measured from the solids, never copied from params.py, so
tests/test_hand.py can compare it with the MuJoCo model in the simulator's own Python. The printing order, the licence and
the notice are copied beside the files. STL, STEP and PNG files of an earlier export that no longer belong to the hand are removed from its folders. First
and last it says which numbers differ from those of the last manifest, or that none does. At the end stands which files differ: those have to be printed
again. Numbers outside the ranges of the page are refused.

The bed stays a parameter without a default. For the owner's Bambu Lab X1 (256 x 256 mm, 0.4 mm nozzle) use
--bed 256 256 --corner 18 28 --front 15: it can't print on its front left corner, and it wipes the nozzle along the front.
Reproducible STEP headers: idea from bimanual-fold hardware/gripper/cad/export.py (MIT, 485dcd9).
"""
import argparse
import contextlib
import hashlib
import json
from pathlib import Path
import re
import shutil
import sys

import cadquery as cq
import numpy as np

from robot.cad_load import combine

from . import order, cad, loop, wristcad, params as P, wristparams as W       # order first: it says in words what is wrong with a number typed into params.py

HERE = Path(__file__).resolve().parent
MANIFEST = HERE / "manifest.json"
SOURCES = "hardware/hand/cad.py", "hardware/hand/spring.py", "robot/tooth.py"        # of the hands. The wrist concept has an identity of its own, wristparams.sha()
OPENINGS = (0., 26., 52., 78., 105.)
STAMP = "2026-12-23T00:00:00"
TOLERANCE, ANGLE = .03, .15
GAP = 5.                    # mm between the brims of two pieces, or between two pieces without one
NAMES = dict(rack_l="rack_l, the LONG one", rack_r="rack_r, the SHORT one", cartridge="cartridge (spring)")         # as order.py calls them
BED = dict(size_mm=[256., 256.], corner_mm=[18., 28.], front_mm=15.)       # the owner's printer, for --check and --limits
JOINT = "palm.plate", "palm.axle", "palm.bolt*", "palm.nut*"
# smallest distances that decide whether the hand moves: name, first bodies, second bodies, openings
GAPS = (("rack to bearing", ("l.rack", "r.rack"), ("bearing+1", "bearing-1"), OPENINGS),
        ("rack to gear", ("l.rack", "r.rack"), ("pinion",), (0., 52., 105.)),
        ("finger in front of the gear", ("l.finger", "r.finger"), ("pinion",), (0., 26.)),
        ("sleeve to the other finger", ("l.sleeve+", "l.sleeve-"), ("r.finger",), OPENINGS),
        ("finger to side wall when open", ("l.finger", "r.finger"), ("frame",), (105.,)),
        ("screw heads to moving parts", ("l.rack", "r.rack", "l.finger", "r.finger"), ("screw*",), OPENINGS),
        ("jaw servo to palm and roll servos", ("servo",), ("palm.palm", "palm.servo+1", "palm.servo-1", *JOINT), (0.,)),
        ("servo plugs to palm and frame", ("palm.plug*",), ("palm.palm", *JOINT, "frame", "palm.case*", "case*"), (0.,)),
        ("wrist joint to roll servos and gears", JOINT, ("palm.servo+1", "palm.servo-1", "palm.gears", "palm.case*"), (0.,)),
        ("roll gears to palm", ("palm.gears",), ("palm.palm", "palm.case*"), (0.,)))


def source_sha():
    """Identity of the code that shapes the parts. An edited cad.py or spring.py, which sets the height of the blades, makes the manifest stale."""
    root = HERE.parents[1]
    return hashlib.sha256(b"".join((root / f).read_bytes() for f in SOURCES)).hexdigest()


def bounds(items):
    b = [i.BoundingBox() for i in items]
    return [round(f(getattr(x, k) for x in b), 3) for k, f in (("xmin", min), ("xmax", max), ("ymin", min), ("ymax", max),
                                                               ("zmin", min), ("zmax", max))]


def lay(piece, side):
    """Turn the named side down and put it on z = 0."""
    axis, angle = {"x+": ((0, 1, 0), 90.), "x-": ((0, 1, 0), -90.), "y+": ((1, 0, 0), -90.), "y-": ((1, 0, 0), 90.),
                   "z-": ((1, 0, 0), 0.), "z+": ((1, 0, 0), 180.)}[side]
    item = piece.rotate(cq.Vector(0, 0, 0), cq.Vector(*axis), angle) if angle else piece
    b = item.BoundingBox()
    return item.translate(cq.Vector(-b.xmin, -b.ymin, -b.zmin))


def hanging(item):
    """Area facing down more steeply than 45 degrees and not on the bed, mm2. Bridges are included."""
    v, f = item.tessellate(TOLERANCE, ANGLE)
    v = np.array([p.toTuple() for p in v])
    a, b, c = (v[np.array(f)[:, i]] for i in range(3))
    n = np.cross(b - a, c - a)
    size = np.linalg.norm(n, axis=1)
    keep = (size > 1e-9) & (np.maximum(np.maximum(a[:, 2], b[:, 2]), c[:, 2]) > .3)
    return float(.5 * size[keep][n[keep, 2] < -.7072 * size[keep]].sum())


def grams(item, material, name=""):
    """(solid, print estimate). TPU parts are thin and print solid, and so do those of order.SOLID."""
    v, rho = item.Volume(), P.DENSITY[material] * 1e-3
    shell = min(v, item.Area() * P.LINE * P.WALLS)
    return rho * v, rho * (v if material == "tpu" or name in order.SOLID else shell + P.INFILL * (v - shell))


def moment(item, g):
    """(g, centre, inertia about it) of a body spread evenly over its solid."""
    return g, np.array(cq.Shape.centerOfMass(item).toTuple()), np.array(cq.Shape.matrixOfInertia(item)) * (g / item.Volume())


def weight(part, item, h):
    if part == "servo":
        return P.SERVO_G
    if part == "bearing":
        return P.BEARING_G
    if part == "rod":
        return P.DENSITY["tube"] * 1e-3 * np.pi / 4. * (P.ROD_D**2 - P.TUBE_BORE**2) * P.rod_length(h)
    if part == "plate":
        return P.DENSITY["plate"] * 1e-3 * item.Volume()
    return grams(item, cad.PARTS[part][0], part)[1]


def bodies(hand):
    """Mass properties of the palm, the frame, both fingers and both toes when closed. Half of the spring moves with the toe.
    Screws are an estimate per body, the wrist's wheel is not the hand's, its pinions, axle and plugs are estimates too."""
    h, groups = P.HANDS[hand], dict(palm=[], fixed=[], l=[], r=[], ltip=[], rtip=[])
    a, b = P.ROLL_GEAR
    for item, g in [(cad.rod("x", P.ROLL_TIP[1] - 1., a, b, s * P.ROLL_Y, 0.), P.PALM_G["pinion"]) for s in (1, -1)] + [
            (cad.rod("x", P.AXLE, P.PALM[0], P.METAL_FRONT, 0., 0.), P.PALM_G["axle"]), (cad.box(80., 88., -20., 20., 13., 18.), P.PALM_G["cable"])]:
        groups["palm"].append(moment(item, g))
    for label, part, item in cad.placed(hand):
        if part in ("screw", "gears", "plug"):
            continue
        key, g = label.split(".")[0] if "." in label else "fixed", weight(part, item, h)
        if part == "cartridge":
            groups[key].append(moment(item, .5 * g))
            groups[key + "tip"].append(moment(item, .5 * g))
        else:
            groups[key + ("tip" if part in ("toe", "cap") else "")].append(moment(item, g))
    out = {}
    for key, rows in groups.items():
        g, x, j = combine(rows)
        extra = P.SCREWS_G["tip" if key.endswith("tip") else key if key in P.SCREWS_G else "finger"]
        scale = (g + extra) / g
        out[key] = dict(g=round(g * scale, 3), mm=[round(v, 3) for v in x], g_mm2=[[round(v * scale, 1) for v in r] for r in j])
    return out


def measured(hand):
    """Outside dimensions of the +y finger, the frame and the palm, read from the solids. pad is the fixed heel, strip the flat
    of the moving toe and nose its round end. The 3 mm shoulder behind the flat, y 4 to 10.4, is not in the model."""
    s = {n: cad.build(n, hand) for n in cad.PARTS}
    cut = lambda item, a, b: item.intersect(cad.box(a, b, -90, 90, -90, 90))
    front = [cut(s[n], P.HEEL, P.HEEL_END) for n in ("finger", "face", "skin", "cartridge")]
    flat = [s[n].intersect(cad.box(P.CAP, P.FLAT_END, 0., P.TOE_THICK, -90, 90)) for n in ("toe", "cap")]
    return dict(stem=bounds([cut(s["finger"], 100., P.HEEL)]), pad=bounds(front),
                strip=bounds(flat), palm=bounds([cut(s["palm"], 40., P.PALM[2])]),
                nose=bounds([cut(s["cap"], P.FLAT_END, 190.)]), frame=bounds([s["frame"], s["keeper"]]),
                sleeve_front=bounds([s["sleeve"]])[1], servo=bounds([cad.servo()]))


def overlaps(hand, openings=OPENINGS):
    """Pairs of bodies that share more than 0.01 mm3, closed to open, and with the toes pushed in."""
    out = []
    for opening, give in [(o, 0.) for o in openings] + [(52., P.GIVE)]:
        items = [(a, s, s.BoundingBox()) for a, _, s in cad.placed(hand, opening, give)]
        for i, (a, s, p) in enumerate(items):
            for b, t, q in items[i + 1:]:
                if any(getattr(p, k + "min") >= getattr(q, k + "max") - 1e-6 or getattr(q, k + "min") >= getattr(p, k + "max") - 1e-6 for k in "xyz"):
                    continue
                if "plug" in a and "plug" in b or "case" in a + b and "servo" in a + b:        # these screws do cut into the servo
                    continue
                v = s.intersect(t).Volume()
                if v > .01:
                    out.append([opening, give, a, b, round(v, 3)])
    return out


def gaps(hand):
    """Smallest distance in mm of the pairs in GAPS over the travel."""
    out, sets = {}, {o: {label: s for label, _, s in cad.placed(hand, o)} for o in OPENINGS}
    find = lambda items, names: [s for n in names for k, s in items.items() if k == n or n[-1] == "*" and k.startswith(n[:-1])]
    for name, first, second, openings in GAPS:
        out[name] = round(min(a.distance(b) for o in openings for a in find(sets[o], first) for b in find(sets[o], second)), 3)
    return out


def shared(a, b):
    """Volume that two bodies share, mm3."""
    p, q = a.BoundingBox(), b.BoundingBox()
    if any(getattr(p, k + "min") >= getattr(q, k + "max") - 1e-6 or getattr(q, k + "min") >= getattr(p, k + "max") - 1e-6 for k in "xyz"):
        return 0.
    return a.intersect(b).Volume()


def enter(hand, wide, order):
    """Both finger sets come in from the front, ``wide`` mm open, in this order: (contacts on the way, what stands then)."""
    items = {k: s for k, _, s in cad.placed(hand, wide)}
    still, out = {k: s for k, s in items.items() if "." not in k and not k.startswith("rod") and k != "keeper"}, []
    late = lambda k: "toe" in k or "cap" in k                      # they follow after the rods
    for side in order:
        moving = {k: s for k, s in items.items() if k[:2] == side + "." and not late(k)}
        for dx in range(3, 43, 3):
            for a, s in moving.items():
                s = s.translate(cq.Vector(dx, 0, 0))
                out += [[side, dx, a, b, round(v, 3)] for b, t in still.items() for v in (shared(s, t),) if v > .01]
        still.update(moving)
    return out, still


def first_finger(hand):
    """Largest shared volume in mm3 on the way in, by the finger that goes first and the opening: 0 is a free way."""
    return {a: {f"{w:g}": max([r[-1] for r in enter(hand, w, a + b)[0]], default=0.) for w in (P.INSERT[0], round(2. * P.MARK * P.PITCH, 1), P.INSERT[1])}
            for a, b in ("lr", "rl")}


def assembly(hand):
    """Contacts on the way in: each finger set comes from the front at the marked opening, the second one past the first, and a
    rod slides in along y. Empty when the order in order.py works."""
    h = P.HANDS[hand]
    out, still = enter(hand, 2. * P.MARK * P.PITCH, P.FIRST + "lr".replace(P.FIRST, ""))
    for s in (1, -1):
        for r in P.RODS:
            path = cad.rod("y", P.ROD_D / 2., 1.5 - P.half(h), P.half(h) + P.rod_length(h), P.ROD_X, s * r)
            out += [["rod", s * r, b, round(v, 3)] for b, t in still.items() for v in (shared(path, t),) if v > .01]
    return out


def coupon_fit():
    """coupon_frame with the servo, a bearing, coupon_pinion and the rack coupon of the present GEAR_PLAY, as the page asks for it. The rack stands
    at seven places, a tooth apart. Overlaps in mm3, and the two gaps that the hand has as well."""
    y, z = P.AXIS_Y, cad.bearing_z()
    still = dict(frame=cad.coupon_frame(), servo=cad.servo(), pinion=cad.build("pinion", "slim"), screws=cq.Compound.makeCompound(cad.case_screws()),
                 bearing=cad.rod("x", P.BEARING[0] / 2., 102., 105., y, z).cut(cad.rod("x", 1.5, 101., 106., y, z)),
                 bolt=cad.screw("button3", 10., 2.4, (105., y, z), (-1, 0, 0)))
    bars = [cad.coupon_bar(P.GEAR_PLAY).translate(cq.Vector(0, k * P.PITCH, 0)) for k in range(-3, 4)]
    hits = [[k, name, round(v, 3)] for k, bar in enumerate(bars, -3) for name, t in still.items() for v in (shared(bar, t),) if v > .01]
    hits += [[a, b, round(v, 3)] for a, b in (("frame", "servo"), ("frame", "pinion"), ("frame", "bearing"), ("pinion", "bearing"), ("pinion", "bolt"))
             for v in (shared(still[a], still[b]),) if v > .01]
    return dict(overlaps=hits, rack_to_bearing=round(min(b.distance(still["bearing"]) for b in bars), 3),
                rack_to_gear=round(min(b.distance(still["pinion"]) for b in bars), 3))


# --- the wrist, wristcad.py: measured from its solids like the hands, but neither printed nor released -------------------
FIXES = "washer_back", "washer_front", "screw cell_top", "nut cell_nut"      # they join foot and hub at the cell, on purpose


def threads():
    """{screw: (the solids it cuts into, how deep that is as a formula of its thread)}. All other overlaps are mistakes."""
    into = {f"screw {f['name']}": f for f in wristcad.fasteners()}
    allowed = {}
    for name, f in into.items():
        servo = {"pitch_case": "pitch_servo", "pitch_mid": "pitch_servo", "pitch_set": "pitch_servo", "yaw_case": "yaw_servo", "pulley_mid": "yaw_servo", "yaw_set": "yaw_servo"}
        found = [v + f["name"][-2:] for k, v in servo.items() if f["name"].startswith(k)]
        allowed[name] = found + ([f["into"]] if f["into"] else [])
    return allowed


def blocked():
    """Puts the wrist together by wristcad.STEPS: [step, what comes in or is tightened, what stands in its way, mm3]. Every part comes in along its way, every screw needs room for its
    head and its key, every nut of the cell for a spanner. Empty when the order works. A screw that no step tightens, and a part that no step brings, are named too. The belt is not elastic: loop_on()."""
    solids = {n: s for n, _, s in wristcad.placed()}
    ways, out, done, screwed = wristcad.paths(), [], {}, threads()
    fixed = {f["name"]: [f"screw {f['name']}", f"nut {f['name']}"] for f in wristcad.fasteners()}

    def meets(step, what, items, stands, own=()):
        for s in items:
            out.extend([step, what, b, round(v, 2)] for b, t in stands.items() if b not in own for v in (shared(s, t),) if v > .05)
    for step, (base, comes, tight) in wristcad.STEPS.items():
        stands = {k: s for b in base for k, s in done[b].items()}
        for name, way in comes.items():
            moving = done[name[5:]] if name.startswith("step ") else {name: solids[name]}
            if name == "belt":
                out.extend([step, *row] for row in loop_on(stands, done["drive"]))
            for mm in (1., 3., 8., 20., 40.) if way and name != "belt" else ():
                meets(step, name, [s.translate(cq.Vector(*way) * mm) for s in moving.values()], stands, [b for b in stands if name in screwed.get(b, ())])       # a part that is turned onto its screw
            stands.update(moving)
        for name in (n for n in ways if n.startswith(tight)) if tight else ():
            meets(step, name, [ways[name][1]], stands, ways[name][0])
        done[step] = dict(stands, **{k: solids[k] for n, ks in fixed.items() if tight and n.startswith(tight) for k in ks if k in solids})
    times = lambda n: sum(n.startswith(tight) for _, _, tight in wristcad.STEPS.values() if tight)
    brought = {k for d in done.values() for k in d}
    return out + [["no step or two", n, "", 0.] for n in ways if times(n) != 1] + [["no step", n, "", 0.] for n in solids if n not in brought]


def loop_on(stands, drive):
    """How the belt gets on, a closed loop of W.PULLEY["long"]: [what moves, what stands in its way, mm3], and a row if the belt is too short for that. The plate with servos, pulleys and bridge stands W.FORWARD nearer to the spindle.
    The loop comes down from above, over the flange of the yaw pulley and over the bridge, down to the height of the teeth. Then the plate goes back until it is tight."""
    need, loose = wristcad.loose_belt()
    out = [["the belt is too short", "", round(need - W.PULLEY["long"], 2)]] if need > W.PULLEY["long"] else []
    near = lambda mm: [(k, s.translate(cq.Vector(mm, 0, 0))) for k, s in drive.items()]
    rest = [(k, s) for k, s in stands.items() if k not in drive]
    for mm in (0., 1., 3., 8., 20., 40.):
        s = loose.translate(cq.Vector(0, 0, mm))
        out += [["belt", b, round(v, 2)] for b, t in rest + near(W.FORWARD) for v in (shared(s, t),) if v > .05]
    for mm in (W.FORWARD, .75 * W.FORWARD, .5 * W.FORWARD, .25 * W.FORWARD, 1.):
        out += [[a, b, round(v, 2)] for a, s in near(mm) for b, t in rest for v in (shared(s, t),) if v > .05]
    return out


TOUCH = .35                 # mm. Two parts that turn against each other and stand nearer than that are a mistake, unless RUBS says why they do
RUBS = {("pinion", "pitch_wheel"): (0., "teeth"), ("roll_pinion", "roll_wheel"): (0., "teeth"), ("belt", "pulley_low"): (.1, "teeth, the belt is drawn without its own"), ("belt", "pulley_high"): (.1, "the same"), ("belt", "rim_"): (.1, "the same"),
        ("belt", "pulley_disc"): (.1, "the belt runs beside the rim of the disc and turns with it"), ("rim_", "hub"): (.25, "PTFE tape between them, they turn when the clutch slips"),
        ("lining", "rim_"): (0., "the clutch"), ("lining", "hub"): (0., "the clutch"), ("lining", "lid"): (0., "the clutch"),
        ("ball_ring", "ball"): (.1, "on the inner ring, so far inside the seal"), ("yaw_shim", "yaw_ball_low"): (.1, "the same"), ("pulley_ring", "yaw_ball_high"): (.1, "the same"), ("axle", "bearing_"): (.1, "the same"),
        ("screw pitch_mid", "pitch_servo"): (0., "its thread in the shaft"), ("screw pulley_mid", "yaw_servo"): (0., "its thread in the shaft")}         # and the least that has to be between them, mm


def turners(items):
    """Every body as (label, what it turns with, solid): unit, yoke and forearm, and what turns by itself between them. A ball bearing comes as two bodies, the inner ring, and the outer one with the seals; a servo as its case and
    its horn. The pinions are discs here."""
    split = {"bearing_rear": ("palm", "unit"), "bearing_front": ("palm", "unit"), "yaw_ball_low": ("yoke", "forearm"), "yaw_ball_high": ("yoke", "forearm")}
    for side in ("+1", "-1"):
        split.update({"ball" + side: ("unit", "yoke"), "neck" + side: ("neck" + side, "yoke"), "pulley_ball" + side: ("forearm", "pulley" + side)})
    out = []
    for n, g, s in items:
        base, side = n.split(" ")[-1], n[-2:] if n[-2:] in ("+1", "-1") else ""
        if n in split:
            b, inner = s.BoundingBox(), next(v for k, v in W.SHOULDER.items() if n.startswith(k))[0] / 2.
            low, high, mid = (b.xmin, b.ymin, b.zmin), (b.xmax, b.ymax, b.zmax), b.center.toTuple()
            k = int(np.argmin(np.subtract(high, low)))
            ring = cad.rod("xyz"[k], inner, low[k] - 1., high[k] + 1., *(v for i, v in enumerate(mid) if i != k))
            out += [(n + ", inner ring", split[n][0], cad.solid(s.intersect(ring))), (n + ", outer ring and seal", split[n][1], cad.solid(s.cut(ring)))]
            continue
        if base.startswith(("pitch_servo", "yaw_servo")):
            v, pitch = -1 if side == "-1" else 1, base.startswith("pitch")
            horn = cad.rod("y", 9.65, *sorted((v * W.PITCH_HORN, v * (W.PITCH_HORN + W.HORN_THICK))), 0., W.AXIS) if pitch else cad.rod("z", 9.65, W.YAW_HORN - W.HORN_THICK, W.YAW_HORN, W.PULLEY["x"], v * W.PULLEY["y"])
            out += [(n + ", horn", ("neck" if pitch else "pulley") + side, cad.solid(s.intersect(horn))), (n + ", case", g, cad.solid(s.cut(horn)))]
            continue
        own = (("roll_", "disc"), "roll" + side), (("pinion", "core_", "dowel_", "pitch_set", "pitch_mid"), "neck" + side), (("shim", "ball_ring"), "unit"), (("rim_",), "rim"), (("lining",), "lining"), \
              (("pulley_shim", "pulley_disc", "pulley_low", "pulley_high", "yaw_set", "pulley_mid"), "pulley" + side), (("belt",), "belt")
        mine = next((w for k, w in own if base.startswith(k) and base != "roll_wheel"), None)
        out.append((n, mine or {"foot": "unit", "leaf": "unit", "hub": "unit"}.get(g, g), plain(n, s) if n.startswith(("pinion", "roll_pinion")) else s))
    return out


def rubs(items):
    """(what turns against each other and is nearer than TOUCH: [one, other, mm], has to be empty; the pairs of RUBS with the smallest distance found). At the angles of the drawing: what passes what on the way is in swings()."""
    rows, bad, meant = [(n, g, s, s.BoundingBox()) for n, g, s in turners(items)], [], {}
    for i, (a, g, s, p) in enumerate(rows):
        for b, h, t, q in rows[i + 1:]:
            if g == h or a.split(",")[0] == b.split(",")[0] or any(getattr(p, k + "min") > getattr(q, k + "max") + TOUCH or getattr(q, k + "min") > getattr(p, k + "max") + TOUCH for k in "xyz"):
                continue
            why = next((k for k in RUBS if a.startswith(k[0]) and b.startswith(k[1]) or b.startswith(k[0]) and a.startswith(k[1])), None)
            d = round(float(s.distance(t)), 3)
            if d < TOUCH and why and d >= RUBS[why][0]:
                meant[" / ".join(why)] = min(d, meant.get(" / ".join(why), 9.))
            elif d < TOUCH:
                bad.append([a, b, d])
    return bad, meant


def locked(items):
    """mm3 that the pin W.LOCK and the 80 mm above it share with anything: its hole in bridge and pulley has to be free, with a hand above it."""
    pin = wristcad.lock()
    b = pin.BoundingBox()
    way = cad.rod("z", W.LOCK["pin"][0] / 2., b.zmin, b.zmax + wristcad.KEY, b.center.x, b.center.y)
    return [[n, round(v, 2)] for n, _, s in items for v in (shared(way, s),) if v > .01]


def closest(first, second, enough=1e3):
    """Smallest distance between two lists of solids in mm, or ``enough`` if it is larger. The pairs whose boxes are nearest come first, so most of them need no look."""
    gap = lambda p, q: np.linalg.norm([max(0., getattr(p, k + "min") - getattr(q, k + "max"), getattr(q, k + "min") - getattr(p, k + "max")) for k in "xyz"])
    a, b = ([(s, s.BoundingBox()) for s in rows] for rows in (first, second))
    for d, i, j in sorted((gap(p, q), i, j) for i, (_, p) in enumerate(a) for j, (_, q) in enumerate(b)):
        if d >= enough:
            break
        enough = min(enough, a[i][0].distance(b[j][0]))
    return enough


def plain(name, s):
    """A toothed part as a disc of its tip radius: enough for what passes it, and a hundred times faster."""
    b = s.BoundingBox()
    if name.startswith("pinion"):
        return cad.rod("y", W.TEETH["pitch"][1] / 2. + 1. + W.SHIFT["pitch"], b.ymin, b.ymax, 0., W.AXIS)
    if name.startswith("roll_"):
        return cad.rod("x", (b.zmax - b.zmin) / 2., b.xmin, b.xmax, .5 * (b.ymin + b.ymax), 0.)
    return s


def swings(items):
    """What passes what when the wrist turns: the smallest distance between the pitching unit and the yoke from level to 103 degrees down, and how far up the hand gets at four roll angles
    before the palm, a roll servo or the coil of the cable comes within .3 mm of the yoke or of a pinion. The converter with its plug and its wires turn with the unit too: their smallest distance
    from the yoke on the whole way, from 20 degrees up to 103 down. And the yaw joint: the smallest distance between what hangs on the spindle and the
    forearm over the whole turn of the simulated joint to both sides, and how far it could turn before that falls below .3 mm, 180 being all the way. Degrees and mm."""
    turn = lambda s, axis, a: s.rotate(cq.Vector(0, 0, 0), cq.Vector(*axis), a) if a else s
    small = "screw", "nut", "shim", "ball", "pulley", "yaw", "washer", "spindle", "hub", "rim", "lining", "lid", "spring", "dowel"
    still = [plain(n, s) for n, g, s in items if (g == "yoke" or n in ("cage_low", "tube30")) and not n.startswith(small)]
    unit = [plain(n, s) for n, g, s in items if g in ("foot", "leaf", "hub") and not n.startswith(("pitch_wheel", "ring", "screw", "nut", "leaf", "crown", "foot", "tube"))]
    rooms = dict(wristcad.rooms())
    coil = [rooms["room_coil"]]
    down = min(closest([turn(s, (0, 1, 0), a) for s in unit + coil], still, 20.) for a in range(0, 104, 8))
    converter = {}
    for n in ("room_board", "room_data"):
        near = 20.
        for a in range(-int(loop.TRAVEL[0]), 1 - int(loop.TRAVEL[1]), 3):
            near = closest([turn(rooms[n], (0, 1, 0), a)], still, near)
        converter[n] = round(float(near), 2)
    front, up = [plain(n, s) for n, g, s in items if n.startswith("roll_pinion")] + [cad.build("palm", "broad")] + [cad.roll_servo(s) for s in (1, -1)], {}
    for roll in (0., 45., 90., 135.):
        moving = [turn(s, (1, 0, 0), roll) for s in front] + unit + coil
        lo, hi = -64., 0.
        while hi - lo > .5:
            mid = .5 * (lo + hi)
            lo, hi = (mid, hi) if closest([turn(s, (0, 1, 0), mid) for s in moving], still, .3) < .3 else (lo, mid)
        up[f"{roll:g}"] = round(-hi, 1)
    fore = [s for n, g, s in items if g == "forearm" and not n.startswith(("yaw_ball", "belt"))]
    hangs = [plain(n, s) for n, g, s in items if g == "yoke" and not n.startswith(("spindle", "yaw_shim", "pulley", "screw clutch"))] + unit + [turn(s, (1, 0, 0), roll) for s in front for roll in (0., 90.)]
    least, free = 20., [180., 180.]
    for i, side in enumerate((1, -1)):
        for a in range(0, 181, 5):
            gap = closest([turn(s, (0, 0, 1), side * a) for s in hangs], fore, 20.)
            least = min(least, gap) if a < W.YAW_TURN + 5. else least
            if gap < .3:
                free[i] = max(0., a - 5.)
                break
    return dict(unit_to_yoke_hand_down_mm=round(float(down), 2), converter_to_yoke_mm=converter, hand_up_deg=up, yoke_to_forearm_mm=round(float(least), 2), yaw_free_deg=min(free), loop=loop_free(items))


def loop_free(items):
    """The cable at the pitch axis on its way from 20 degrees up to 103 down: the smallest distance between its surface and everything but the mast it is tied to and the tube it goes into, in mm, and its smallest radius."""
    least = {}
    unit, other = ([(n, plain(n, s)) for n, g, s in items if g in gs and n not in ("tray", "spindle") and not n.startswith(("belt", "leaf"))] for gs in (("palm", "foot", "hub"), ("yoke", "forearm")))
    near = lambda s: s.BoundingBox().xmin < 60. and s.BoundingBox().xmax > -90. and s.BoundingBox().zmin < 100.
    other = [(n, s) for n, s in other if near(s)]
    for deg in list(loop.shapes())[::3] + [int(loop.TRAVEL[1])]:
        line = cq.Wire.makePolygon([cq.Vector(*map(float, p)) for p in loop.curve(deg)[::3]])
        with_hand = line.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), deg)
        for what, turned, rows in (("unit", with_hand, unit), ("yoke", line, other)):
            for n, s in rows:
                v = turned.distance(s) - W.LOOP["thick"] / 2.
                if v < least.get(what, (99.,))[0]:
                    least[what] = round(float(v), 2), n, deg
    return dict({k: list(v) for k, v in least.items()}, radius_mm=round(min(r for _, r, _ in loop.shapes().values()), 1))


def meshes():
    """Smallest way between the flanks of each pair of toothed wheels in mm, in the plane of the teeth. PLAY / 2 cos 20 at each flank when both stand where they are drawn."""
    from shapely.affinity import rotate, translate
    from shapely.geometry import Polygon
    out = {}
    for name, (a, b) in W.TEETH.items():
        big, pinion = (Polygon(wristcad.gear(name, small)) for small in (False, True))
        far, least = .5 * (a + b), 9.
        for k in range(24):                                         # over one tooth
            t = 360. / a * k / 24.
            least = min(least, rotate(big, t, origin=(0, 0)).distance(translate(rotate(pinion, 180. + 180. / b - t * a / b, origin=(0, 0)), far, 0.)))
        out[name] = round(least, 3)
    return out


def wrist():
    """The wrist of wristcad.py, measured from its solids: contacts, depth of the threads, distances, the ways of every part and key, swing, and weights."""
    items, rooms, allowed = wristcad.placed(), [(n, "room", s) for n, s in wristcad.rooms()], threads()
    hits, deep = [], {}
    screws = {f"screw {f['name']}": f for f in wristcad.fasteners()}
    every = items + rooms
    for i, (a, p, s) in enumerate(every):
        for b, q, t in every[i + 1:]:
            if p == q == "room" or p == "room" and b == "spool" or q == "room" and a == "spool":
                continue
            v = shared(s, t)
            pair = next(((x, y) for x, y in ((a, b), (b, a)) if y in allowed.get(x, ())), None)
            if pair:
                d = screws[pair[0]]["d"]
                if pair[1] == screws[pair[0]]["into"]:
                    deep[pair[0][6:]] = round(v / (np.pi / 4. * (d**2 - (W.CELL["core"] if pair[1] == "cell" else W.HOLES[d][1])**2)), 2)
            elif v > .01:
                hits.append([a, b, round(v, 3)])
    fixed, loose = ([(n, s) for n, g, s in items if g in gs and n not in FIXES and n != "cell"] for gs in (("hub",), ("palm", "foot")))
    cell_ = next(s for n, _, s in items if n == "cell")
    near = lambda first, second: round(float(closest([plain(n, s) for n, s in first], [plain(n, s) for n, s in second])), 3)
    leaves = [(n, s) for n, g, s in items if g == "leaf"]
    gaps_ = {"foot to hub": near(fixed, loose), "cell to hub": near([("cell", cell_)], [r for r in fixed if "tongue_nut" not in r[0]]),
             "leaves to the M3 and the tube": near(leaves, [(n, s) for n, _, s in items if n in ("tube", "screw cell_top")]),
             "flanks of the teeth": meshes()}
    palm = {}
    front = [(n, s) for n, g, s in items if n in ("roll_wheel", "spool", "bearing_front", "plate") or n.startswith("screw post")]
    for hand in P.HANDS:                                            # the palm turns around the front of the wrist
        turns = [s for a, _, s in cad.placed(hand) if a in ("palm.palm", "palm.plate") or a.startswith(("palm.bolt", "palm.servo"))]
        palm[hand] = round(min(s.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), a).distance(t) for a in (0., 45., 90.) for s in turns for _, t in front), 3)
        inside = [(a, s) for a, _, s in cad.placed(hand) if a.startswith("palm.") and "gears" not in a and "case" not in a]
        for n, g, s in items:
            if g == "palm" and n != "axle":
                v = max(shared(s, t) for a, t in inside if not (n.startswith(("screw roll_mid", "screw roll_set")) and a.startswith("palm.servo")))         # these have their thread in the horn
                if v > .01:
                    hits.append([n, f"{hand} palm", round(v, 3)])
    base = lambda a: a[:-2] if a[-2:] in ("+1", "-1") else a
    like, made = dict(wristcad.names()), {}
    def heavy(a, s):
        key = base(like.get(a, a))
        return wristcad.WEIGHT.get(key, wristcad.WEIGHT.get(base(a), wristcad.G[wristcad.PARTS[like[a]][1] if a in like else "steel"] * 1e-3 * s.Volume()))
    groups = {}
    for a, g, s in items:
        groups.setdefault(g, []).append(moment(s, heavy(a, s)))
        if a in wristcad.PARTS:
            b = (lay(s, wristcad.PRINTED[a]) if a in wristcad.PRINTED else s).BoundingBox()
            made[a] = dict(moves=g, material=wristcad.PARTS[a][1], made=wristcad.PARTS[a][2], count=wristcad.PARTS[a][3], g=round(heavy(a, s), 2), box_mm=[round(v, 2) for v in (b.xlen, b.ylen, b.zlen)])
            if a in wristcad.PRINTED:
                made[a].update(down=wristcad.PRINTED[a], hanging_mm2=round(hanging(lay(s, wristcad.PRINTED[a])), 1), supports=a in wristcad.SUPPORTS, solid=a in wristcad.SOLID)
    whole = combine([r for g in ("foot", "leaf", "hub") for r in groups[g]])
    case = [s for a, g, s in items if g in ("foot", "leaf", "hub") and not a.startswith(("pitch_wheel", "ring", "roll_wheel", "screw pitch", "nut pitch"))]
    ends = max(s.BoundingBox().ymax for a, _, s in items if a in ("screw axis", "nut axis"))
    touching, meant = rubs(items)
    return dict(note="NOT RELEASED: drawn and calculated, nothing built", sha256=W.sha(), ends_mm=round(max(ends, *(-s.BoundingBox().ymin for a, _, s in items if a in ("screw axis", "nut axis"))), 2), overlaps=hits, threads_mm=deep, blocked=blocked(), rubs=touching, meant_to_rub_mm=meant, lock_pin=locked(items), gaps_mm=gaps_, palm_mm=palm, swing=swings(items),
                box_mm=bounds(case), rooms_mm={n: bounds([s]) for n, _, s in rooms}, grams={g: round(sum(r[0] for r in rows), 1) for g, rows in groups.items()}, pitching=dict(g=round(whole[0], 1), mm=[round(float(v), 2) for v in whole[1]]),
                count=dict(bodies=len(items), screws=sum(a.startswith("screw") for a, _, _ in items)), parts=made)


def write_step(item, path):
    item.exportStep(str(path))
    text = path.read_bytes().decode("latin-1")
    text, n = re.subn(r"(FILE_NAME\('[^']*',)'[^']*'", rf"\1'{STAMP}'", text, count=1)
    if n != 1:
        raise ValueError("No FILE_NAME in the STEP header")
    path.write_bytes(text.encode("latin-1"))


def drawing(path):
    """Outline and holes of the metal plate in mm, for a laser cutter. The countersink of the M6 hole is drilled by hand: such a shop has none for so small a part."""
    y, z, _ = P.METAL
    flat = cq.Workplane("XY").rect(2. * y, 2. * z).extrude(1.).cut(cq.Workplane("XY").circle(3.2).extrude(1.)).cut(cq.Workplane("XY").pushPoints(cad.bolts()).circle(2.75).extrude(1.))
    cq.exporters.export(flat.faces("<Z"), str(path), exportType="DXF")


def entry(name, item, material, count, side, out):
    print_side = lay(item, side)
    b = print_side.BoundingBox()
    solid_g, print_g = grams(item, material, name)
    row = dict(material=material, count=count, down=side, volume_mm3=round(item.Volume(), 2), solid_g=round(solid_g, 2),
               print_g=round(print_g, 2), print_box_mm=[round(v, 2) for v in (b.xlen, b.ylen, b.zlen)],
               hanging_mm2=round(hanging(print_side), 1), supports=name in order.SUPPORTS, brim_mm=order.BRIM if name in order.BRIMS else 0, solid=name in order.SOLID)
    if out:
        write_step(item, out / f"{name}.step")
        print_side.exportStl(str(out / f"{name}.stl"), TOLERANCE, ANGLE)
        row["stl_sha256"] = hashlib.sha256((out / f"{name}.stl").read_bytes()).hexdigest()
    return row


def manifest(out=None, bed=None, known=None):
    """Everything about the hand, measured from the solids. ``bed``: as BED, to arrange the plates as well. ``known``: what was measured of the wrist concept before, which no
    printed part needs: it is taken over if neither its numbers nor its code have changed."""
    data = dict(format="hand/1", params_sha256=P.sha(), numbers=order.numbers(), source_sha256=source_sha(), cadquery=cq.__version__,
                note="Simulation and CAD only. print_g is an estimate; nothing has been printed or weighed.",
                print_settings=order.SETTINGS, hands={}, coupons={})
    for hand in P.HANDS:
        folder = out / hand if out else None
        if folder:
            folder.mkdir(parents=True, exist_ok=True)
        parts = {n: entry(n, cad.build(n, hand), *cad.PARTS[n], folder) for n in cad.PARTS}
        data["hands"][hand] = dict(measured=measured(hand), bodies=bodies(hand), overlaps=overlaps(hand), gaps_mm=gaps(hand), assembly=assembly(hand),
                                   first_finger=first_finger(hand), parts=parts)
    folder = out / "coupons" if out else None
    if folder:
        folder.mkdir(exist_ok=True)
    for n, item in cad.coupons().items():
        data["coupons"][n] = entry(n, item, cad.COUPONS[n][0], 1, cad.COUPONS[n][1], folder)
        data["coupons"][n]["try"], data["coupons"][n]["needs"] = cad.COUPONS[n][2:]
    data["coupon_fit"] = coupon_fit()
    data["wrist"] = known if known and known["sha256"] == W.sha() else wrist()
    if bed:
        data["bed"], data["plates"] = bed, plates(bed["size_mm"], bed["corner_mm"], bed["front_mm"], out)
    data["plate"] = dict(size_mm=[2. * P.METAL[0], 2. * P.METAL[1], P.METAL[2]], g=round(weight("plate", cad.plate(), None), 2))
    if out:
        (out / "metal").mkdir(exist_ok=True)
        write_step(cad.plate(), out / "metal/wrist_plate.step")
        drawing(out / "metal/wrist_plate.dxf")
        tidy(out, data)
        (out / "PRINTING_ORDER.txt").write_text(order.text(out) + "\n" + order.assembly())
        for name in ("NOTICE", "LICENSE.CERN-OHL-P-2.0.txt"):
            shutil.copy(HERE / name, out / name)
    return data


def arrange(bed, corner=(0., 0.), front=0., gap=GAP):
    """Shelf packing, one material per plate: {plate: [(name, solid, brim)]}. Between two pieces lie both their brims and ``gap``, so
    that brims never join. Raises if a part does not fit the given bed."""
    jobs = [("coupons", n, item, *cad.COUPONS[n][:2], 1) for n, item in cad.coupons().items()]
    jobs += [(hand, n, cad.build(n, hand), m, side, count) for hand in P.HANDS for n, (m, count, side) in cad.PARTS.items()]
    made, last = {}, None
    for group in ("coupons", *P.HANDS):
        for material in ("petg", "tpu"):
            rows = []
            for _, name, item, _, side, count in (j for j in jobs if j[0] == group and j[3] == material):
                item, brim = lay(item, side), order.BRIM if name in order.BRIMS else 0.
                b = item.BoundingBox()
                if b.ylen > b.xlen:
                    item = item.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 90.).translate(cq.Vector(b.ylen, 0, 0))
                w, d = max(b.xlen, b.ylen) + 2. * brim, min(b.xlen, b.ylen) + 2. * brim
                if w + 2 * gap > max(bed) or d + 2 * gap > min(bed):
                    raise SystemExit(f"{group}: {name}, {w:.0f} x {d:.0f} mm with its brim, does not fit a {bed[0]:.0f} x {bed[1]:.0f} mm bed")
                rows += [(name, item, brim, w, d)] * count
            left = lambda y: corner[0] + gap if y < corner[1] else gap
            start = max(gap, front)
            n, x, y, row, sheet = 1, left(start), start, 0., []
            alone = lambda name: name in order.WRIST          # a plate of their own: they need bought parts and another infill
            for name, item, brim, w, d in sorted(rows, key=lambda r: (alone(r[0]), -r[4], -r[3], r[0])):
                if x + w + gap > bed[0]:
                    y += row + gap
                    x, row = left(y), 0.
                if y + d + gap > bed[1] or alone(name) and any(not alone(other) for other, *_ in sheet):
                    made[f"{group}_{material}_{n}"], sheet, n, x, y, row = sheet, [], n + 1, left(start), start, 0.
                sheet.append((name, item.translate(cq.Vector(x + brim, y + brim, 0)), brim))
                x, row = x + w + gap, max(row, d)
            made[f"{group}_{material}_{n}"] = sheet
    return made


def plates(bed, corner, front, out=None):
    """What the manifest says about every plate. With ``out`` also its STL file and its picture."""
    folder, table = out and out / f"plates_{bed[0]:.0f}x{bed[1]:.0f}", {}
    if folder:
        folder.mkdir(parents=True, exist_ok=True)
    for name, sheet in arrange(bed, corner, front).items():
        pieces = []
        for part, item, brim in sheet:
            b = item.BoundingBox()
            pieces.append(dict(name=part, x_mm=[round(b.xmin, 2), round(b.xmax, 2)], y_mm=[round(b.ymin, 2), round(b.ymax, 2)], brim_mm=brim,
                               supports=part in order.SUPPORTS, solid=part in order.SOLID))
        table[name] = dict(pieces=pieces)
        if folder:
            cq.Compound.makeCompound([item for _, item, _ in sheet]).exportStl(str(folder / f"{name}.stl"), TOLERANCE, ANGLE)
            table[name]["stl_sha256"] = hashlib.sha256((folder / f"{name}.stl").read_bytes()).hexdigest()
            picture(name, sheet, bed, corner, front, folder / f"{name}.png")
            print(folder / f"{name}.stl", len(sheet), "parts")
    return table


def picture(name, sheet, bed, corner, front, path, supports=order.SUPPORTS, solid_=order.SOLID):
    """The plate from above as the slicer shows it, with the name of every piece."""
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import pyplot as plt
    from matplotlib.collections import PolyCollection
    from matplotlib.patches import Rectangle
    fig, ax = plt.subplots(figsize=(11., 11.8))
    ax.add_patch(Rectangle((0, 0), *bed, fc="#fafafa", ec="#222222", lw=1.5))
    ax.add_patch(Rectangle((0, 0), *corner, fc="#dddddd", ec="none"))
    ax.text(corner[0] / 2., corner[1] / 2., "keep\nfree", ha="center", va="center", fontsize=7, color="#555555")
    ax.axhline(front, color="#bbbbbb", lw=.8, ls=":")
    grey, orange, red, blue = "#a9b4c2", "#f0a040", "#d9534f", "#4a90d9"
    for part, item, brim in sheet:
        v, f = item.tessellate(.2, .4)
        v = np.array([p.toTuple() for p in v])
        order_ = sorted(f, key=lambda t: max(v[i, 2] for i in t))            # painted from below
        top = v[:, 2].max()
        shade = [.72 + .28 * max(v[i, 2] for i in t) / top for t in order_]
        base = np.array(matplotlib.colors.to_rgb(red if part in supports else blue if part in solid_ else orange if brim else grey))
        ax.add_collection(PolyCollection([v[list(t), :2] for t in order_], facecolors=[tuple(base * s) for s in shade], edgecolors="none"))
        b = item.BoundingBox()
        if brim:
            ax.add_patch(Rectangle((b.xmin - brim, b.ymin - brim), b.xlen + 2 * brim, b.ylen + 2 * brim, fill=False, ec="#b05a00", lw=1., ls="--"))
        label = lambda y, text, size: ax.text((b.xmin + b.xmax) / 2., y, text, ha="center", va="center", fontsize=size, weight="bold", linespacing=1.05,
                                              bbox=dict(boxstyle="round,pad=.1", fc="white", ec="none", alpha=.82))
        name_ = NAMES.get(part, part)
        if b.ylen < 34.:                                        # name above, brim below: across the piece they would hide it and its dots
            label(b.ymax + 2.5, name_, 7.)
            if brim:
                label(b.ymin - 2.5, f"brim {brim:.0f} mm", 6.5)
        else:
            label((b.ymin + b.ymax) / 2., name_ + ("\nSUPPORTS ON" if part in supports else "\nINFILL 100%" if part in solid_ else ""), 7.5)
    ax.set(xlim=(-3, bed[0] + 3), ylim=(-3, bed[1] + 3), aspect="equal", xlabel="front of the printer, mm")
    ax.set_title(f"{name}   ({len(sheet)} piece{'s' * (len(sheet) > 1)}, seen from above)\nred: supports ON, on build plate only     orange: brim, dashed line     blue: infill 100%     grey: nothing to set", fontsize=11)
    fig.tight_layout()
    fig.savefig(path, dpi=130, metadata=dict(Software=None))
    plt.close(fig)


def tidy(out, data):
    """Remove STL, STEP and PNG files of an earlier export that this one did not write. Nothing else in the folder is touched."""
    keep = {out / hand / f"{n}{e}" for hand, h in data["hands"].items() for n in h["parts"] for e in (".stl", ".step")}
    keep |= {out / "coupons" / f"{n}{e}" for n in data["coupons"] for e in (".stl", ".step")}
    keep |= {out / f"plates_{x:.0f}x{y:.0f}" / f"{n}{e}" for x, y in [data["bed"]["size_mm"]] for n in data["plates"] for e in (".stl", ".png")} if "bed" in data else set()
    for folder in (*(out / h for h in data["hands"]), out / "coupons", *out.glob("plates_*")):
        for path in sorted(folder.iterdir()):
            if path.suffix in (".stl", ".step", ".png") and path not in keep:
                path.unlink()
                print("removed", path)


@contextlib.contextmanager
def numbers(values):
    """Build with other numbers than those in params.py."""
    kept = {k: getattr(P, k) for k in values}
    try:
        for k, v in values.items():
            setattr(P, k, v)
        cad.build.cache_clear()
        yield
    finally:
        for k, v in kept.items():
            setattr(P, k, v)
        cad.build.cache_clear()


def corners():
    """The ends of everything the page allows: one number at a time, then all at once in 13 mixtures. The mixtures are a Plackett-Burman table
    (12 rows, up to 11 numbers) and all upper ends: any two numbers meet in each of their four combinations. Not all 1,024 are built."""
    for k, ends in P.LIMITS.items():
        for v in ends:
            yield {k: v}
    row = [1, 1, 0, 1, 1, 1, 0, 0, 0, 1, 0]
    assert len(P.LIMITS) <= len(row)
    for r in [row[-i:] + row[:-i] for i in range(11)] + [[0] * 11, [1] * 11]:
        yield {k: ends[i] for (k, ends), i in zip(P.LIMITS.items(), r)}


def marks():
    """Enough of every coupon to see whether a number changed it. The moments of inertia see holes that move apart, which leave volume and centre as they are."""
    inertia = lambda item: [v for row in cad.cq.Shape.matrixOfInertia(item) for v in row]
    return {n: (item.Volume(), item.Area(), *item.Center().toTuple(), *bounds([item]), *inertia(item)) for n, item in cad.coupons().items()}


def follows(before, name):
    """What is wrong if a changed number moves other coupons than order.again() names. A size that the plates had already needs none of its own."""
    now = marks()
    moved, named = {n for n in now if not np.allclose(now[n], before[n], rtol=0., atol=1e-3)}, set(order.again(name))
    if getattr(P, name) in P.TRY.get(name, ()):
        named = {n for n in named if not n[-1].isdigit() and n != "coupon_seats"}
    return [] if moved == named else [f"{name} = {getattr(P, name):g} changes {sorted(moved)}, order.again() says {sorted(named)}"]


def limits(bed, corner, front):
    """Every corner must export: [(numbers, what is wrong)]. One number at a time is looked at closed and half open with the toe pushed in, and the
    coupons that carry the number must follow it, and no others."""
    bad, before = [], marks()
    for values in corners():
        with numbers(values):
            found = list(P.problems())
            if not found:
                try:
                    for hand in P.HANDS:
                        found += [[hand, *r] for r in overlaps(hand, OPENINGS if len(values) > 1 else (0.,))]
                        found += [[hand, "assembly", *r] for r in assembly(hand)] if len(values) > 1 else []
                    found += coupon_fit()["overlaps"]
                    found += [x for k, v in values.items() if len(values) == 1 and v != P.SHARED[k] for x in follows(before, k)]
                    arrange(bed, corner, front)
                except (ValueError, SystemExit, AssertionError) as error:
                    found.append(repr(error))
        print("ok " if not found else "BAD", " ".join(f"{k}={v:g}" for k, v in values.items()), found or "", flush=True)
        bad += [(values, found)] if found else []
    return bad


def differences(a, b, path=""):
    """Where two manifests disagree beyond rounding. File hashes are not compared: --check writes no files."""
    if isinstance(a, dict) and isinstance(b, dict):
        return [d for k in sorted(set(a) | set(b)) if k != "stl_sha256" for d in differences(a.get(k), b.get(k), f"{path}/{k}")]
    if isinstance(a, list) and isinstance(b, list) and len(a) == len(b):
        return [d for i, (x, y) in enumerate(zip(a, b)) for d in differences(x, y, f"{path}/{i}")]
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        return [] if abs(a - b) <= 1e-3 + 1e-5 * abs(a) else [f"{path}: {a} against {b}"]
    return [] if a == b else [f"{path}: {a} against {b}"]


def main():
    ap = argparse.ArgumentParser(prog="hardware.hand.export", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--bed", type=float, nargs=2, metavar=("X", "Y"))
    ap.add_argument("--corner", type=float, nargs=2, metavar=("X", "Y"), default=(0., 0.), help="front left corner to keep free")
    ap.add_argument("--front", type=float, default=0., help="strip along the front edge to keep free, mm")
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--limits", action="store_true")
    ap.add_argument("--design", action="store_true", help="numbers that are not on the owner's page were changed on purpose")
    ap.add_argument("--set", action="append", default=[], metavar="NAME=VALUE")
    a = ap.parse_args()
    trial = {k: float(v) for k, v in (s.split("=") for s in a.set)}
    if set(trial) - set(P.LIMITS):
        ap.error(f"--set knows {', '.join(P.LIMITS)}")
    bed = dict(size_mm=a.bed, corner_mm=list(a.corner), front_mm=a.front) if a.bed else None
    with numbers(trial):
        if P.problems():
            raise SystemExit("; ".join(P.problems()))
        if a.limits:
            sys.exit(bool(limits(BED["size_mm"], BED["corner_mm"], BED["front_mm"])))
        if a.check:
            found = differences(json.loads(MANIFEST.read_text()), manifest(bed=BED))
            print("\n".join(found) or "the committed manifest matches a fresh build")
            sys.exit(bool(found))
        if not a.out:
            ap.error("--out is required")
        old = json.loads(MANIFEST.read_text())
        if not a.design and order.strange(old["numbers"], order.numbers()):
            raise SystemExit("\n".join(order.strange(old["numbers"], order.numbers())))
        print("\n".join(order.news(old["numbers"], order.numbers())), f"\nBuilding the files takes about {order.MINUTES} minutes.\n", flush=True)
        a.out.mkdir(parents=True, exist_ok=True)
        data = manifest(a.out, bed, None if a.design else old["wrist"])
        print("\n" + "\n".join(order.closing(old, data)))
        if not trial:
            MANIFEST.write_text(json.dumps(data, indent=1) + "\n")


if __name__ == "__main__":
    main()
