"""Write STEP, STL and hardware/hand/manifest.json from the CAD. Needs the CAD Python (CadQuery 2.6.1), not MuJoCo.

  cd <worktree>
  PYTHONDONTWRITEBYTECODE=1 PYTHONPATH= /path/to/cad/python -B -m hardware.hand.export --out <folder>
  ... --bed 256 256       also arrange print plates for a bed of that size, coupons first
  ... --check             build and compare with the committed manifest, write nothing

STEP files are in the assembly frame, STL files lie on their print side at z = 0. Neither is tracked by git:
the generator and the manifest are. The manifest is measured from the solids, never copied from params.py, so
tests/test_hand.py can compare it with the MuJoCo model in the simulator's own Python. The printing order, the licence and
the notice are copied beside the files.

The bed stays a parameter without a default. For the owner's Bambu Lab X1 (256 x 256 mm, 0.4 mm nozzle) use
--bed 256 256 --corner 18 28 --front 15: it can't print on its front left corner, and it wipes the nozzle along the front.
Reproducible STEP headers: idea from bimanual-fold hardware/gripper/cad/export.py (MIT, 485dcd9).
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import shutil
import sys

import cadquery as cq
import numpy as np

from robot.cad_load import combine

from . import cad, order, params as P

HERE = Path(__file__).resolve().parent
MANIFEST = HERE / "manifest.json"
OPENINGS = (0., 26., 52., 78., 105.)
STAMP = "2026-12-23T00:00:00"
TOLERANCE, ANGLE = .03, .15
# smallest distances that decide whether the hand moves: name, first bodies, second bodies, openings
GAPS = (("rack to bearing", ("l.rack", "r.rack"), ("bearing+1", "bearing-1"), OPENINGS),
        ("rack to gear", ("l.rack", "r.rack"), ("pinion",), (0., 52., 105.)),
        ("finger in front of the gear", ("l.finger", "r.finger"), ("pinion",), (0., 26.)),
        ("sleeve to the other finger", ("l.sleeve+", "l.sleeve-"), ("r.finger",), OPENINGS),
        ("finger to side wall when open", ("l.finger", "r.finger"), ("frame",), (105.,)),
        ("screw heads to moving parts", ("l.rack", "r.rack", "l.finger", "r.finger"), ("screw*",), OPENINGS),
        ("jaw servo to palm and roll servos", ("servo",), ("palm.palm", "palm.servo+1", "palm.servo-1", "palm.axle"), (0.,)),
        ("roll gears to palm", ("palm.gears",), ("palm.palm", "palm.case*"), (0.,)))


def source_sha():
    """Identity of the code that shapes the parts. An edited cad.py makes the manifest stale."""
    root = HERE.parents[1]
    return hashlib.sha256(b"".join((root / f).read_bytes() for f in ("hardware/hand/cad.py", "robot/tooth.py"))).hexdigest()


def bounds(items):
    b = [i.BoundingBox() for i in items]
    return [round(f(getattr(x, k) for x in b), 3) for k, f in (("xmin", min), ("xmax", max), ("ymin", min), ("ymax", max),
                                                               ("zmin", min), ("zmax", max))]


def lay(piece, side):
    """Turn the named side down and put it on z = 0."""
    axis, angle = {"x+": ((0, 1, 0), 90.), "x-": ((0, 1, 0), -90.), "y+": ((1, 0, 0), -90.), "y-": ((1, 0, 0), 90.),
                   "z-": ((1, 0, 0), 0.)}[side]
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


def grams(item, material):
    """(solid, print estimate). TPU parts are thin and print solid."""
    v, rho = item.Volume(), P.DENSITY[material] * 1e-3
    shell = min(v, item.Area() * P.LINE * P.WALLS)
    return rho * v, rho * (v if material == "tpu" else shell + P.INFILL * (v - shell))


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
    return grams(item, cad.PARTS[part][0])[1]


def bodies(hand):
    """Mass properties of the palm, the frame, both fingers and both toes when closed. Half of the spring moves with the toe.
    Screws are an estimate per body, the wrist's wheel is not the hand's, its pinions, axle and plugs are estimates too."""
    h, groups = P.HANDS[hand], dict(palm=[], fixed=[], l=[], r=[], ltip=[], rtip=[])
    a, b = P.ROLL_GEAR
    for item, g in [(cad.rod("x", P.ROLL_TIP[1] - 1., a, b, s * P.ROLL_Y, 0.), P.PALM_G["pinion"]) for s in (1, -1)] + [
            (cad.rod("x", P.AXLE[0], P.PALM[0], P.AXLE[2] - 4., 0., 0.), P.PALM_G["axle"]), (cad.box(80., 88., -20., 20., 13., 18.), P.PALM_G["cable"])]:
        groups["palm"].append(moment(item, g))
    for label, part, item in cad.placed(hand):
        if part in ("screw", "gears"):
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
                if "case" in a + b and "servo" in a + b:        # these screws do cut into the servo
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


def assembly(hand):
    """Contacts on the way in: each finger set comes from the front at the marked opening, the second one past the first, and a
    rod slides in along y. Empty when the order in order.py works."""
    out, h, wide = [], P.HANDS[hand], 2. * P.MARK * P.PITCH
    items = {k: s for k, _, s in cad.placed(hand, wide)}
    still = {k: s for k, s in items.items() if "." not in k and not k.startswith("rod") and k != "keeper"}
    late = lambda k: "toe" in k or "cap" in k                      # they follow after the rods
    for side in "lr":
        moving = {k: s for k, s in items.items() if k[:2] == side + "." and not late(k)}
        for dx in range(3, 40, 3):
            for a, s in moving.items():
                s = s.translate(cq.Vector(dx, 0, 0))
                out += [[side, dx, a, b, round(v, 3)] for b, t in still.items() for v in (s.intersect(t).Volume(),) if v > .01]
        still.update(moving)
    for s in (1, -1):
        for r in P.RODS:
            path = cad.rod("y", P.ROD_D / 2., 1.5 - P.half(h), P.half(h) + P.rod_length(h), P.ROD_X, s * r)
            out += [["rod", s * r, b, round(v, 3)] for b, t in still.items() for v in (path.intersect(t).Volume(),) if v > .01]
    return out


def write_step(item, path):
    item.exportStep(str(path))
    text = path.read_bytes().decode("latin-1")
    text, n = re.subn(r"(FILE_NAME\('[^']*',)'[^']*'", rf"\1'{STAMP}'", text, count=1)
    if n != 1:
        raise ValueError("No FILE_NAME in the STEP header")
    path.write_bytes(text.encode("latin-1"))


def entry(name, item, material, count, side, out):
    print_side = lay(item, side)
    b = print_side.BoundingBox()
    solid_g, print_g = grams(item, material)
    row = dict(material=material, count=count, down=side, volume_mm3=round(item.Volume(), 2), solid_g=round(solid_g, 2),
               print_g=round(print_g, 2), print_box_mm=[round(v, 2) for v in (b.xlen, b.ylen, b.zlen)],
               hanging_mm2=round(hanging(print_side), 1), supports=name in order.SUPPORTS, brim_mm=order.BRIM if name in order.BRIMS else 0)
    if out:
        write_step(item, out / f"{name}.step")
        print_side.exportStl(str(out / f"{name}.stl"), TOLERANCE, ANGLE)
        row["stl_sha256"] = hashlib.sha256((out / f"{name}.stl").read_bytes()).hexdigest()
    return row


def manifest(out=None):
    data = dict(format="hand/1", params_sha256=P.sha(), source_sha256=source_sha(), cadquery=cq.__version__,
                note="Simulation and CAD only. print_g is an estimate; nothing has been printed or weighed.",
                print_settings=order.SETTINGS, hands={}, coupons={})
    for hand in P.HANDS:
        folder = out / hand if out else None
        if folder:
            folder.mkdir(parents=True, exist_ok=True)
        parts = {n: entry(n, cad.build(n, hand), *cad.PARTS[n], folder) for n in cad.PARTS}
        data["hands"][hand] = dict(measured=measured(hand), bodies=bodies(hand), overlaps=overlaps(hand), gaps_mm=gaps(hand), assembly=assembly(hand), parts=parts)
    folder = out / "coupons" if out else None
    if folder:
        folder.mkdir(exist_ok=True)
    for n, item in cad.coupons().items():
        data["coupons"][n] = entry(n, item, cad.COUPONS[n][0], 1, cad.COUPONS[n][1], folder)
        data["coupons"][n]["try"], data["coupons"][n]["needs"] = cad.COUPONS[n][2:]
    if out:
        (out / "PRINTING_ORDER.txt").write_text(order.text() + "\n" + order.assembly())
        for name in ("NOTICE", "LICENSE.CERN-OHL-P-2.0.txt"):
            shutil.copy(HERE / name, out / name)
    return data


def plates(bed, out, corner=(0., 0.), front=0., gap=5.):
    """Shelf packing, one material per plate. Raises if a part does not fit the given bed."""
    jobs = [("coupons", n, item, *cad.COUPONS[n][:2], 1) for n, item in cad.coupons().items()]
    left = lambda y: corner[0] + gap if y < corner[1] else gap
    jobs += [(hand, n, cad.build(n, hand), m, side, count) for hand in P.HANDS for n, (m, count, side) in cad.PARTS.items()]
    made = {}
    for group in ("coupons", *P.HANDS):
        for material in ("petg", "tpu"):
            items = [lay(j[2], j[4]) for j in jobs if j[0] == group and j[3] == material for _ in range(j[5])]
            boxes = [(i, i.BoundingBox()) for i in items]
            boxes = [(i.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 90.).translate(cq.Vector(b.ylen, 0, 0)), b.ylen, b.xlen)
                     if b.ylen > b.xlen else (i, b.xlen, b.ylen) for i, b in boxes]
            start = max(gap, front)
            n, x, y, row, sheet = 1, left(start), start, 0., []
            for item, w, d in sorted(boxes, key=lambda r: -r[2]):
                if max(w + 2 * gap, d + 2 * gap) > max(bed) or min(w, d) + 2 * gap > min(bed):
                    raise SystemExit(f"{group}: a {w:.0f} x {d:.0f} mm part does not fit a {bed[0]:.0f} x {bed[1]:.0f} mm bed")
                if x + w + gap > bed[0]:
                    y += row + gap
                    x, row = left(y), 0.
                if y + d + gap > bed[1]:
                    made[f"{group}_{material}_{n}"], sheet, n, x, y, row = sheet, [], n + 1, left(start), start, 0.
                sheet.append(item.translate(cq.Vector(x, y, 0)))
                x, row = x + w + gap, max(row, d)
            made[f"{group}_{material}_{n}"] = sheet
    folder = out / f"plates_{bed[0]:.0f}x{bed[1]:.0f}"
    folder.mkdir(parents=True, exist_ok=True)
    for name, sheet in made.items():
        cq.Compound.makeCompound(sheet).exportStl(str(folder / f"{name}.stl"), TOLERANCE, ANGLE)
        print(folder / f"{name}.stl", len(sheet), "parts")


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
    a = ap.parse_args()
    if P.problems():
        raise SystemExit("; ".join(P.problems()))
    if a.check:
        found = differences(json.loads(MANIFEST.read_text()), manifest())
        print("\n".join(found) or "the committed manifest matches a fresh build")
        sys.exit(bool(found))
    if not a.out:
        ap.error("--out is required")
    data = manifest(a.out)
    MANIFEST.write_text(json.dumps(data, indent=1) + "\n")
    if a.bed:
        plates(a.bed, a.out, a.corner, a.front)


if __name__ == "__main__":
    main()
