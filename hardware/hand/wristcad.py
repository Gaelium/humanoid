"""The wrist behind the palm, with the seat of the force sensor. A CONCEPT: NOT FOR PRINTING, not built, not tested. Same frame as cad.py, mm.

  /path/to/cad/python -B -m hardware.hand.wristcad --out <folder>      STEP files in place, and pictures. No STL and no print plate on purpose

It goes where the simulated robot has a plain spindle and a trunnion, and fits both hands. The palm stays as it is. From the palm to the forearm:
  axle      12 mm, turns with the palm, in two bearings 6901. A shaft collar between them takes push and pull
  carriage  bearing housing (printed), the fixed 44-tooth roll wheel, two metal plates and three blocks
  leaves    two strips of spring steel, 39 mm apart. Bending, side force and twist go through them
  hub       two metal plates and two blocks between the pitch wheels. The wheels sit on stub axles, an M6 in each, as at the palm
  cell      a 20 kg bar, upright between the leaves. Its upper end is screwed on the hub, a thin strip and an M3 screw pull and push the lower one
  pins      two, fixed in the hub, with .5 mm of play in the plates of the carriage: the end stop in both directions
Putting it together, so that every screw can be reached (thought through on the solids, not tried): 1 leaves, strip and cell on their blocks; 2 the carriage plates from both sides;
3 bearings, collar and axle into the housing, the roll wheel in front with its four screws from behind; 4 the housing from the front on the fork of the plates, then its eight
screws; 5 stub axles on the hub plates from inside, then these plates with the pins on the top blocks; 6 the pitch wheels from outside, they keep the pins in; 7 tray, board, wires.
The palm comes on the axle last, as today. A driver reaches the adapter from behind, through the lower block of the rear leaf.
The calculation is in cell.py. Without the sensor the bar, the strip and the converter stay out and an M4 on each side ties the carriage to the hub.
Not designed and not drawn: teeth, the arms that carry the stub axles, the yaw joint, both servo drives of the pitch, the forearm, and any cable beyond the hub.

Where it comes from: hardware/BOM.md already asks for a load cell with an axial flexure per hand. A pair of parallel leaves and a single point cell are
standard elements. No drawing of somebody else was used but the outside dimensions of the bought parts, see NOTICE.
"""
import argparse
from functools import lru_cache
from pathlib import Path

import cadquery as cq

from . import params as P
from .cad import HEAD, box, rod, solid

HEADS = dict(HEAD, flat4=(4., 2.3))
# name: (moves with, material, made how)
PARTS = {
    "axle": ("palm", "steel", "bought, sawn"), "ring": ("palm", "petg", "printed"), "collar": ("palm", "steel", "bought"), "shim": ("palm", "steel", "bought"),
    "bearing_rear": ("carriage", "steel", "bought"), "bearing_front": ("carriage", "steel", "bought"),
    "housing": ("carriage", "petg", "printed"), "roll_wheel": ("carriage", "steel", "bought gear, bored"),
    "carriage+1": ("carriage", "plate", "laser cut"), "carriage-1": ("carriage", "plate", "laser cut"),
    "front_low": ("carriage", "plate", "sawn and drilled"), "rear_low": ("carriage", "plate", "sawn and drilled"), "link": ("carriage", "plate", "sawn and drilled"),
    "front_low_clamp": ("carriage", "steel", "laser cut"), "rear_low_clamp": ("carriage", "steel", "laser cut"), "link_clamp": ("carriage", "steel", "laser cut"),
    "leaf_front": ("leaves", "steel", "laser cut"), "leaf_rear": ("leaves", "steel", "laser cut"),
    "strip": ("link", "steel", "laser cut"), "pull_screw": ("link", "steel", "bought"), "pull_nut": ("link", "steel", "bought"), "adapter": ("cell", "steel", "bought"),
    "cell": ("cell", "plate", "bought"),
    "hub+1": ("hub", "plate", "laser cut"), "hub-1": ("hub", "plate", "laser cut"), "front_top": ("hub", "plate", "sawn and drilled"), "rear_top": ("hub", "plate", "sawn and drilled"),
    "front_top_clamp": ("hub", "steel", "laser cut"), "rear_top_clamp": ("hub", "steel", "laser cut"), "pin_front": ("hub", "steel", "bought"), "pin_rear": ("hub", "steel", "bought"),
    "pitch_wheel+1": ("hub", "plate", "bought gear, bored"), "pitch_wheel-1": ("hub", "plate", "bought gear, bored"), "stub+1": ("hub", "steel", "bought, sawn"), "stub-1": ("hub", "steel", "bought, sawn"),
    "tray": ("hub", "petg", "printed"), "board": ("hub", "petg", "bought")}
OPTIONAL = "strip", "pull_screw", "pull_nut", "adapter", "cell", "link", "link_clamp", "tray", "board"          # stay out of a hand without the sensor
PRINTED = {"housing": "x-", "ring": "x-", "tray": "z-"}             # and the side that would lie on the bed
ROOMS = "room_board", "room_plug", "room_wire", "room_bus"         # air that has to stay free for the board, its plug, the wires of the cell and the servo cable
WEIGHT = dict(board=2.3)                                            # g, its page
SLIT = .15                                                          # between housing and plates, per side


def csk(kind, length, core, at, way):
    """Countersunk screw whose head ends flush at ``at``."""
    r = HEADS[kind][0]
    at, way = cq.Vector(*at), cq.Vector(*way)
    return cq.Solid.makeCylinder(core / 2., length, at, way).fuse(cq.Solid.makeCone(r, core / 2., r - core / 2., at, way))


def cut_xz(points, y0, y1):
    """An (x, z) outline between two y."""
    return cq.Workplane("XZ", origin=(0, y1, 0)).polyline(points).close().extrude(y1 - y0).val()


def screws():
    """[(moves with, solid)]: every screw of the unit, as wide as its thread. All heads are countersunk and flush: the plates pass each other .6 mm apart."""
    out, b = [], P.BLOCKS
    y1, y3 = P.WRIST_Y[1], P.WRIST_Y[3]
    for s in (1, -1):
        for x, z in ((15.5, -23.9), (-23.5, -23.9)):                # carriage plates to the low blocks
            out.append(("carriage", csk("flat4", 10., 4., (x, s * y1, z), (0, -s, 0))))
        for z in (0., 6.):                                          # and to the block of the strip
            out.append(("link", csk("flat3", 6., 3., (1.5, s * y1, z), (0, -s, 0))))
        for x, z in ((26., 14.5), (36., 14.5), (26., -14.5), (36., -14.5)):     # housing on the plates, into the plastic behind them
            out.append(("carriage", csk("flat3", 10., 3., (x, s * 17., z), (0, -s, 0))))
        for x, z in ((7., 19.8), (-22., 23.), (-18.7, 14.5)):       # hub plates to the top blocks
            out.append(("hub", csk("flat4", 10., 4., (x, s * y3, z), (0, -s, 0))))
        for x, z in wheel_bolts():                                  # pitch wheel on the hub plate, from outside: it covers the screws of that plate
            out.append(("hub", csk("flat4", 10., 4., (x, s * P.PITCH_GEAR[1], z), (0, -s, 0))))
        out.append(("hub", csk("flat6", 12., 6., (0., s * P.WRIST_Y[2], 0.), (0, s, 0))))          # stub axle, metal on metal
        for x, way, z in ((8., 1, -18.5), (-31., 1, -18.5)):        # leaves, below
            out.append(("carriage", csk("flat4", 10., 4., (x, s * 6.5, z), (way, 0, 0))))
        for x, way, z in ((14.508, -1, 14.4), (-31., 1, 14.4)):     # leaves, on top
            out.append(("hub", csk("flat4", 10., 4., (x, s * 6.5, z), (way, 0, 0))))
        out.append(("link", csk("flat3", 8., 3., (7.5, s * 6.5, 3.), (-1, 0, 0))))
        for z in (16.2, -16.2):                                     # the fixed roll wheel, from behind through the housing
            out.append(("carriage", csk("flat3", 25., 3., (20.3, s * 4.2, z), (1, 0, 0))))
        out.append(("hub", csk("flat3", 8., 3., (-22., s * 5., 30.), (0, 0, -1))))                 # tray on the rear block
    out.append(("hub", csk("flat5", 25., 5., (-31., 0., b["rear_top"][2] + 10.), (1, 0, 0))))      # through clamp, leaf and block into the cell
    return out


def wheel_bolts():
    return (10., -9.), (-6., 12.5), (-13., -6.)


def lock_screws():
    """The two M4 of a hand without the sensor, and the slotted shims below them."""
    x, z = P.LOCK
    y1, y2, y3 = P.WRIST_Y[1:]
    out = []
    for s in (1, -1):
        out += [csk("flat4", 6., 4., (x, s * y3, z), (0, -s, 0)), rod("y", 4., *sorted((s * y1, s * y2)), x, z).cut(box(x - 5., x, -20., 20., z - 2.1, z + 2.1), rod("y", 2.1, -20., 20., x, z))]
    return out


@lru_cache(maxsize=None)
def build(name):
    """One part at rest."""
    y0, y1, y2, y3 = P.WRIST_Y
    back, step, start, end = P.WRIST_X
    b, c, half = P.BLOCKS, P.CLAMP, .5 * P.LEAVES["wide"]
    side = -1 if name.endswith("-1") else 1
    span = lambda a, z: sorted((side * a, side * z))
    (bore, outer, wide), (rear, front) = P.RACE
    r, x, t = bore / 2., P.CELL["x"], P.LEAVES["t"]
    driver = rod("x", 2.4, -40., -19., 0., -P.CELL["holes"] / 2.)   # from behind through leaf and block to the adapter: it sets the zero of the cell
    drilled = lambda item, *who: item.cut(*[s for group, s in screws() if group in who])
    if name == "axle":
        return solid(rod("x", r, rear - 1.2, P.AXLE_SEAT, 0., 0.).cut(rod("x", 3.01, P.AXLE_SEAT - 14., P.AXLE_SEAT + 1, 0., 0.)))
    if name in ("ring", "collar", "shim"):
        a, z, d = dict(ring=(rear + wide, P.COLLAR[0], 16.), collar=P.COLLAR, shim=(P.COLLAR[1], front, 16.))[name]
        return solid(rod("x", d / 2., a, z, 0., 0.).cut(rod("x", r + (.1 if name == "ring" else 0.), a - 1, z + 1, 0., 0.)))
    if name.startswith("bearing"):
        a = rear if name.endswith("rear") else front
        return solid(rod("x", outer / 2., a, a + wide, 0., 0.).cut(rod("x", r, a - 1, a + wide + 1, 0., 0.)))
    if name == "roll_wheel":                                        # a lip in front holds the outer ring of the front bearing
        a, z = P.ROLL_GEAR
        return solid(drilled(rod("x", P.ROLL_TIP[0], a, z, 0., 0.).cut(rod("x", outer / 2., a - 1, front + wide, 0., 0.), rod("x", 10.5, a, z + 1, 0., 0.)), "carriage"))
    if name == "housing":
        a, z = P.ROLL_GEAR
        out = box(start, 20.3, -17., 17., -13.5, 19.5).fuse(box(20.2, a, -17., 17., -19.5, 19.5), box(17., 25., -6., 6., 19.4, 23.5))
        cuts = [rod("x", outer / 2., rear, a + 1, 0., 0.), rod("x", 10.5, start - 1, rear + 1, 0., 0.),        # one straight bore with a lip behind the rear bearing
                box(40.8, a + 1, -30., 30., -30., 30.).cut(rod("x", 20.4, 40., a + 2, 0., 0.)),                # the roll pinions pass in front
                rod("z", 3.5, 10., 30., .5 * sum(P.COLLAR), 0.), rod("y", 1.8, -10., 10., 21., 21.5)]          # key for the collar, and a cable tie for the servo cable
        for s in (1, -1):
            for v in (1, -1):
                cuts.append(box(start - 1, a + 1, *sorted((s * (y0 - SLIT), s * (y1 + SLIT))), *sorted((v * (7.5 - SLIT), v * (17. + SLIT)))))
        return solid(drilled(out.cut(*cuts), "carriage"))
    if name.startswith("carriage"):
        out = cut_xz([(back, -28.5), (step + 7.5, -28.5), (step + 7.5, -17.), (end, -17.), (end, 17.), (step, 17.), (step, 9.2), (back, 9.2)], *span(y0, y1)).cut(box(start, end + 1, -20., 20., -7.5, 7.5))
        out = out.cut(*[rod("y", P.STOP_PIN / 2. + P.STOP, -20., 20., *at) for at in P.STOPS], rod("y", 2., -20., 20., *P.LOCK))
        return solid(drilled(out, "carriage", "link"))
    if name.startswith("hub"):
        out = cut_xz([(back, -8.), (-20., -17.), (14.5, -17.), (14.5, 24.), (-8., 28.), (back, 28.)], *span(y2, y3))
        out = out.cut(*[rod("y", P.STOP_PIN / 2., -20., 20., *at) for at in P.STOPS], rod("y", 2.1, -20., 20., *P.LOCK),
                      cq.Solid.makeCone(4.2, 2.1, 2.1, cq.Vector(P.LOCK[0], side * y3, P.LOCK[1]), cq.Vector(0, -side, 0)))
        return solid(drilled(out, "hub"))
    if name in b:
        w = y0 if name.endswith("low") or name == "link" else y2
        x0, x1, z0, z1 = b[name]
        return solid(drilled(box(x0, x1, -w, w, z0, z1), *(("carriage", "link") if w == y0 else ("hub",))).cut(driver))
    if name.endswith("clamp"):
        x0, x1, z0, z1 = b[name[:-6]]
        a = dict(front_low_clamp=x0 - t - c, front_top_clamp=x1 + t, link_clamp=P.STRIP["x"] + P.STRIP["t"] / 2.).get(name, x0 - t - c)
        w = P.STRIP["wide"] / 2. if name == "link_clamp" else half
        return solid(drilled(box(a, a + (7.5 - a if name == "link_clamp" else c), -w, w, z0, min(z1, 25.)), "carriage", "hub", "link").cut(driver))
    if name.startswith("leaf"):
        a = P.LEAVES["x"][name.endswith("front")]
        z1 = b["front_top" if name.endswith("front") else "rear_top"][3]
        return solid(drilled(box(a - t / 2., a + t / 2., -half, half, b["rear_low"][2], min(z1, 25.)), "carriage", "hub").cut(driver))
    if name == "strip":
        a, u, w, (z0, z1) = P.STRIP["x"], P.STRIP["t"] / 2., P.STRIP["wide"] / 2., P.STRIP["z"]
        return solid(drilled(box(a - u, a + u, -w, w, z1, b["link"][3]).fuse(box(a - u, a + u, -w, w, z0 - 1., z1 + .01), box(a - u, a + u, -4., 4., z0 - 4., z0)), "link").cut(rod("x", 1.5, 0., 9., 0., z0)))
    low = -P.CELL["holes"] / 2.
    if name == "pull_screw":
        a = P.STRIP["x"] + P.STRIP["t"] / 2.
        return solid(rod("x", 1.5, a - P.CELL_SCREW[0], a + .01, 0., low).fuse(rod("x", HEAD["button3"][0], a, a + HEAD["button3"][1], 0., low)))
    if name == "pull_nut":
        a = P.STRIP["x"] - P.STRIP["t"] / 2.
        return solid(rod("x", 3.1, a - 2.4, a, 0., low).cut(rod("x", 1.5, a - 3, a + 1, 0., low)))
    if name == "adapter":                                           # M5 outside, M3 inside, 5 mm long, flush with the back of the cell
        a = x - P.CELL["square"] / 2.
        return solid(rod("x", P.CELL["core"] / 2., a, a + 5., 0., low).cut(rod("x", 1.5, a - 1, a + 6., 0., low)))
    if name == "cell":
        a, h, (e, d) = P.CELL["square"] / 2., P.CELL["long"] / 2., P.CELL["eye"]
        out = box(x - a, x + a, -a, a, -h, h).cut(rod("y", e, -a - 1, a + 1, x, d), rod("y", e, -a - 1, a + 1, x, -d), rod("x", P.CELL["core"] / 2., x - a - 1, x + a + 1, 0., low))
        return solid(drilled(out, "hub"))
    if name.startswith("pin"):
        return solid(rod("y", P.STOP_PIN / 2., -y3, y3, *P.STOPS[name.endswith("rear")]))
    if name.startswith("pitch_wheel"):
        a, z, tip = P.PITCH_GEAR
        return solid(drilled(rod("y", tip, *span(a, z), 0., 0.).cut(rod("y", r + .02, -30., 30., 0., 0.)), "hub"))
    if name.startswith("stub"):
        return solid(rod("y", r, *span(y3, y3 + 16.), 0., 0.).cut(rod("y", 3.01, *span(y3 - 1., y3 + 12.), 0., 0.)))
    (long, w, thick), (a, z), h = P.BOARD["size"], P.BOARD["at"], b["rear_top"][3]
    if name == "board":
        return solid(box(a, a + long, -w / 2., w / 2., z, z + thick))
    if name == "tray":                                              # four posts under the corners. A hole lets the wires of the cell through
        out = box(back, a + long + 1., -13., 13., h, h + 2.).fuse(*[rod("z", 2.4, h + 1.9, z, u, v) for u in (a + 2.5, a + long - 2.5) for v in (w / 2. - 2.5, 2.5 - w / 2.)], box(-3.5, 2., -4., 4., h, h + 2.))
        return solid(drilled(out.cut(rod("z", 2.2, h - 1, h + 3, x, 0.), rod("z", 1.8, h - 1, h + 3, -.6, 2.), rod("z", 1.8, h - 1, h + 3, -.6, -2.)), "hub"))
    raise KeyError(name)


def rooms():
    """Air for the board, its plug and the cables, as solids: (name, solid)."""
    (long, w, thick), (a, z), d = P.BOARD["size"], P.BOARD["at"], P.BOARD["wire"] / 2.
    top, x, front = z + thick, P.CELL["x"], a + long + 2. * d + .3
    l, u, v = P.BOARD["plug"]
    wire = rod("z", d, P.CELL["long"] / 2., 32., x, 0.).fuse(rod("x", d, x, front, 0., 32.), rod("z", d, 32., top + 7., front, 0.), rod("x", d, front - 6., front, 0., top + 7.))
    bus = rod("z", 2.5, 24., 40., 21., 0.).fuse(rod("x", 2.5, 4.5, 21., 0., 40.), rod("z", 2.5, 31., 40., 4.5, 0.))
    return [("room_board", box(a, a + long, -w / 2., w / 2., top, top + P.BOARD["tall"])), ("room_plug", box(a - l, a, -u / 2., u / 2., z - .5, z - .5 + v)),
            ("room_wire", wire), ("room_bus", bus)]


def placed(shift=0., sensor=True):
    """Every body as (label, moves with, solid). ``shift`` moves carriage and axle along x; the leaves and the strip are left out then, because they bend."""
    out = [(n, PARTS[n][0], build(n)) for n in PARTS if sensor or n not in OPTIONAL]
    out += [(f"screw{i}", g, s) for i, (g, s) in enumerate(screws()) if sensor or g != "link"]
    if not sensor:
        out += [(f"lock{i}", "lock", s) for i, s in enumerate(lock_screws())]
    if shift:
        moves = lambda n, g: g in ("palm", "carriage") or n in ("link", "link_clamp") or n.startswith("screw") and g == "link"
        out = [(n, g, s.translate(cq.Vector(shift, 0, 0)) if moves(n, g) else s) for n, g, s in out if g != "leaves" and n not in ("strip", "pull_screw", "pull_nut")]
    return out


def pictures(folder):
    """Four views: whole, from behind with the cable room, cut in the middle, and open from one side."""
    items = placed()
    room = [("room", s) for _, s in rooms()]
    half = box(-200., 300., .01, 200., -200., 200.)
    paint = lambda pairs: [(COLOURS[g], s) for g, s in pairs]
    draw(paint([(g, s) for _, g, s in items]), -40., 25., folder / "front.png", TITLE + "from the front and above")
    draw(paint([(g, s) for _, g, s in items] + room), -150., 25., folder / "back.png", TITLE + "from behind, yellow is room for cables")
    draw(paint([(g, c) for g, c in ((g, s.intersect(half)) for g, s in [(g, s) for _, g, s in items] + room) if c.Volume() > 1e-3]), -90., 0., folder / "cut.png", TITLE + "cut in the middle")
    hidden = lambda n, s: n.endswith("-1") or n.startswith("screw") and s.Center().y < -8.
    draw(paint([(g, s) for n, g, s in items if not hidden(n, s)]), -75., 12., folder / "open.png", TITLE + "without the plates of one side")
    from .cad import placed as hand
    for name in P.HANDS:
        whole = [("hand", s) for n, _, s in hand(name, 60.) if n != "palm.gears" and ".plug" not in n]
        draw(paint(whole + [(g, s) for _, g, s in items]), -50., 30., folder / f"with_{name}.png", TITLE + f"with the {name} hand")


def main():
    from .export import write_step
    ap = argparse.ArgumentParser(prog="hardware.hand.wristcad", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, required=True)
    folder = ap.parse_args().out / "CONCEPT_NOT_FOR_PRINTING"
    folder.mkdir(parents=True, exist_ok=True)
    for name in PARTS:
        write_step(build(name), folder / f"{name}.step")
    write_step(cq.Compound.makeCompound([s for _, _, s in placed()]), folder / "whole.step")
    pictures(folder)
    print("written to", folder)


TITLE = "CONCEPT, not for printing: "
COLOURS = dict(palm="#c98a4b", carriage="#5b8fc9", leaves="#d9534f", link="#8e5bb5", cell="#3f9b57", hub="#9aa5b1", lock="#111111", room="#f2d64b", hand="#e6ddd0")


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
