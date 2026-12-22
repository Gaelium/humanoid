"""CadQuery solids of the hand, in the hand frame of params.py (mm). Finger parts are the +y finger, closed.

  /path/to/cad/python -B -m hardware.hand.export     builds everything; this module writes nothing

Gear flanks come from robot/tooth.py, whose clearance was checked phase by phase. The box, solid and coupon
habits follow hardware/cx_gripper/model.py. Robonine published STEP and STL only, so the frame, the four-rod
guide and the fingers are modelled anew from its principle and measurements. See NOTICE.
"""
from functools import lru_cache
from math import cos, pi, radians, sin

import cadquery as cq

from robot import tooth

from . import params as P

# part: (material, count per hand, side that lies on the print bed)
PARTS = {
    "frame": ("petg", 1, "x-"), "finger": ("petg", 2, "y+"), "face": ("petg", 2, "y+"), "skin": ("tpu", 2, "y+"),
    "cartridge": ("petg", 2, "y-"), "toe": ("petg", 2, "z-"), "cap": ("tpu", 2, "z-"), "rack_l": ("petg", 1, "x+"),
    "rack_r": ("petg", 1, "x+"), "pinion": ("petg", 1, "x+"), "sleeve": ("petg", 4, "y-"), "holder": ("petg", 1, "x+")}
BOUGHT = ("servo", "rod", "bearing")


def box(x0, x1, y0, y1, z0, z1):
    assert x0 < x1 and y0 < y1 and z0 < z1, (x0, x1, y0, y1, z0, z1)
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))


def rod(axis, r, a, b, u, v):
    """Cylinder along an axis from a to b; u, v are the other two coordinates in x, y, z order."""
    start = dict(x=(a, u, v), y=(u, a, v), z=(u, v, a))[axis]
    way = dict(x=(1, 0, 0), y=(0, 1, 0), z=(0, 0, 1))[axis]
    return cq.Solid.makeCylinder(r, b - a, cq.Vector(*start), cq.Vector(*way))


def extrude(points, x0, x1):
    """A (y, z) outline extruded along x."""
    return cq.Workplane("YZ", origin=(x0, 0, 0)).polyline([tuple(map(float, p)) for p in points]).close().extrude(x1 - x0).val()


def solid(piece):
    item = piece.clean()
    if not item.isValid() or len(item.Solids()) != 1 or item.Volume() <= 0.:
        raise ValueError("Expected one valid closed part")
    return item.Solids()[0]


def opposite(piece):
    """The same part on the -y finger."""
    return piece.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), 180.)


def frame(h):
    w, inner = P.half(h), P.half(h) - h.wall
    x0, x1 = P.PLATE
    out = box(x0, x1, -w, w, -P.SPAN, P.SPAN).fuse(
        box(x1 - .01, P.FRONT, inner, w, -P.SPAN, P.SPAN), box(x1 - .01, P.FRONT, -w, -inner, -P.SPAN, P.SPAN))
    cuts = [rod("x", P.HORN[2] / 2., x0 - 1, x1 + 1, P.AXIS_Y, 0.)]
    y0, y1 = P.AXIS_Y - 10.4, P.AXIS_Y + 35.4                       # servo case and its raised patch
    cuts += [box(x0 - 1, P.SERVO_FACE, y0, y1, -12.6, 12.6), box(x0 - 1, P.SERVO_FACE + 1.25, P.AXIS_Y + 8.7, y1, -7.3, 7.3)]
    for y, z in ((29., 10.25), (29., -10.25), (8.3, 10.25)):
        cuts += [rod("x", 1.1, x0 - 1, x1 + 1, P.AXIS_Y + y, z), rod("x", 2.3, x1 - 3., x1 + 1, P.AXIS_Y + y, z)]
    for s in (1, -1):
        for z in P.RODS:                                            # blind on the -y side, open on the other
            cuts.append(rod("y", P.ROD_D / 2. + .05, -w + 1.5, w + 1, P.ROD_X, s * z))
        cuts += [rod("x", 1.7, x0 - 1, x1 + 1, s * (inner - 4.), z) for z in (-21.5, 21.5)]
    for y0, y1 in ((-inner + 9., -29.), (35.5, inner - 9.)):        # lighter beside the servo
        cuts.append(box(x0 - 1, x1 + 1, y0, y1, -15., 15.))
    reach = max(-P.rack_y(h, 1)[0], h.opening / 2. + P.rack_y(h, -1)[1])
    if reach > inner - .5:                                          # the racks run into the side walls
        for s in (1, -1):
            cuts += [box(P.RACK[0] - .5, P.RACK[1] + .5, *sorted((s * (inner - 1), s * (w + 1))), *sorted((t * 8.5, t * 17.5)))
                     for t in (1, -1)]
    out = out.cut(*cuts)
    for s in (1, -1):
        z = s * (P.RACK_BACK + P.BEARING[0] / 2.)
        out = out.fuse(rod("x", 2.5, x1 - .01, P.RACK[0] + .4, P.AXIS_Y, z)).cut(rod("x", 1.25, x0 - 1, x1 + 5, P.AXIS_Y, z))
    return solid(out)


def screws(h):
    """y of the two M2.5 screws that hold a rack."""
    return 4., h.root - 3.5


def finger(h):
    t, s, y0, back = h.root, P.TOE_WIDTH / 2., P.SKIN, P.SKIN + P.FACE
    up, down = P.RODS
    gap = P.SLEEVE_D / 2. + P.CLEAR
    parts = [box(P.SLAB, P.HEEL, y0, t, -25.5, 25.5),
             box(107.2, P.SLAB + .01, y0, t, down + gap, 25.5),                       # around the rod at +20
             box(110.5, P.SLAB + .01, y0, t, -up + gap, down - gap),                  # and the one at -9.5
             box(*P.LEG, y0, t, 9., P.RACK_BACK),
             box(P.HEEL, P.HEEL_END, back, t, -s, s)]
    if h.heel > P.TOE_WIDTH:
        parts += [box(P.HEEL, P.HEEL_END, y0, t, s, h.heel / 2.), box(P.HEEL, P.HEEL_END, y0, t, -h.heel / 2., -s)]
    w = s - P.SIDE
    cuts = [box(P.CAVITY, P.HEEL_END + 1, back - 1, back + P.BLADE_B + 2 * P.SLIDE, -w, w)]
    cuts += [rod("y", P.SLEEVE_D / 2. + .05, 0., t + 1, P.ROD_X, z) for z in (up, -down)]
    cuts += [rod("x", 1.05, P.LEG[0] - 1, P.LEG[1] + .1, y, 14.1) for y in screws(h)]
    cuts += [rod("y", 1.25, 0., t + 1, 139., z) for z in (-20., 20.)]
    cuts += [rod("y", 1.25, 0., 10.5, 131., z) for z in (-20., 20.)]
    return solid(parts[0].fuse(*parts[1:]).cut(*cuts))


def face(h):
    s = P.TOE_WIDTH / 2.
    out = box(P.HEEL, P.HEEL_END, P.SKIN, P.SKIN + P.FACE, -s, s)
    for x in (131., 139.):
        for z in (-20., 20.):                                       # M3 countersunk, flush under the skin
            out = out.cut(rod("y", 1.65, 0., 5., x, z), cq.Solid.makeCone(3.15, 1.65, 1.5, cq.Vector(x, P.SKIN, z), cq.Vector(0, 1, 0)))
    return solid(out)


def skin(h):
    return solid(box(P.HEEL, P.HEEL_END, 0., P.SKIN, -h.heel / 2., h.heel / 2.))


def cartridge(h=None, thick=P.BLADE_T, give=0.):
    """Flat spring: base and spine stay, rails and crossbar move. The rails stop on the base after GIVE.
    ``give`` draws it pushed in, with straight blades, for the clearance check."""
    y0 = P.SKIN + P.FACE + P.SLIDE
    y1, out = y0 + P.BLADE_B, P.TOE_WIDTH / 2. - P.SIDE - P.SLIDE
    rail = out - 2.5
    spine = rail - P.blade()
    base, stop = P.CAVITY + 6., P.CAVITY + 6. + P.GIVE
    b = lambda x0, x1, z0, z1: box(x0, x1, y0, y1, z0, z1)
    m = lambda x0, x1, z0, z1: b(x0 - give, x1 - give, *sorted((z0, z1)))
    parts = [b(P.CAVITY + P.SLIDE, base, -out, out), b(base - .01, 159., -spine, spine), b(157.2, 159., -5.8, 5.8),
             m(162.5, P.CAP, -out, out)]
    for s in (1, -1):
        parts += [m(stop, 162.51, s * rail, s * out), m(154., 162.51, s * 6.3, s * 8.8), m(154., 157.2 - P.OUT, s * 3.9, s * 6.31)]
        for x in (146.2, 149.8):
            z0, z1 = s * (spine - .01), s * (rail + .01)
            line = [(x, z0), (x + thick, z0), (x + thick - give, z1), (x - give, z1)]
            parts.append(cq.Workplane("XZ", origin=(0, y1, 0)).polyline(line).close().extrude(P.BLADE_B).val())
    cuts = [rod("y", 1.7, y0 - 1, y1 + 1, 139., z) for z in (-20., 20.)]
    mid = (y0 + y1) / 2.
    for z in (-16., 16.):                                           # M3 nuts drop in from outside
        cuts += [box(163.6 - give, 166.1 - give, mid - 2.8, y1 + 1, z - 2.8, z + 2.8), rod("x", 1.7, 162. - give, 168., mid, z)]
    return solid(parts[0].fuse(*parts[1:]).cut(*cuts))


def toe(h=None, width=P.TOE_WIDTH):
    s, mid = width / 2., P.SKIN + P.FACE + P.SLIDE + P.BLADE_B / 2.
    lo, hi = P.CAP_T, P.TOE_THICK - P.CAP_T
    out = box(P.CAP, P.FLAT_END, lo, hi, -s, s).fuse(rod("z", (hi - lo) / 2., -s, s, P.FLAT_END, P.TOE_THICK / 2.),
                                                     box(P.CAP, P.TOE, lo, 10.4, -s, s))
    cuts = [box(173., 174.6, hi - .4, hi + 1, -s - 1, s + 1)]       # groove for the bead of the cap
    if width > 40.:
        cuts += [rod("x", 1.7, P.CAP - 1, P.TOE + 1, mid, z) for z in (-16., 16.)]
    return solid(out.cut(*cuts))


def cap(h=None, width=P.TOE_WIDTH, clear=0.):
    """Slides over the toe from the side. ``clear`` opens the inside, for the coupon."""
    s, t, c = width / 2., P.TOE_THICK, P.CAP_T - clear
    out = box(P.CAP, P.FLAT_END, 0., c, -s, s).fuse(
        rod("z", t / 2., -s, s, P.FLAT_END, t / 2.).cut(box(P.CAP, P.FLAT_END, -1, t + 1, -s - 1, s + 1),
                                                        rod("z", t / 2. - c, -s - 1, s + 1, P.FLAT_END, t / 2.)),
        box(172.2, P.FLAT_END, t - c, t, -s, s), box(173.1, 174.5, t - c - .3, t - c + .01, -s, s))
    return solid(out)


def rack(h, side, play=P.GEAR_PLAY, ends=None):
    """Toothed bar in its own finger's frame. A gap between two teeth sits on the pinion axis when closed."""
    mesh = side * P.AXIS_Y
    y0, y1 = ends or P.rack_y(h, side)
    low = pi / 4. + play / 4. - 1.25 * tooth.TAN
    high = pi / 4. + play / 4. + tooth.TAN
    line = [(y0, P.RACK_BACK), (y0, 11.25)]
    for k in range(-40, 40):
        teeth = [(k * pi + low, 11.25), (k * pi + high, 9.), ((k + 1) * pi - high, 9.), ((k + 1) * pi - low, 11.25)]
        if mesh + teeth[0][0] > y0 + .2 and mesh + teeth[-1][0] < y1 - .2:
            line += [(mesh + y, z) for y, z in teeth]
    out = extrude(line + [(y1, 11.25), (y1, P.RACK_BACK)], *P.RACK)
    if ends is None:
        for y in screws(h):
            out = out.cut(rod("x", 1.4, P.RACK[0] - 1, P.RACK[1] + 1, y, 14.1), rod("x", 2.5, P.RACK[0] - 1, P.RACK[0] + 1.7, y, 14.1))
    return solid(out)


def pinion(h=None, play=P.GEAR_PLAY, hub=True):
    x0, x1, x2 = P.GEAR
    out = extrude(tooth.pinion(play, 12), x1, x2)
    if hub:
        out = out.fuse(rod("x", 10., x0, x1 + .01, 0., 0.))
        out = out.cut(*[rod("x", 1.4, x0 - 1, x0 + 3., P.HORN[0] * cos(radians(a)), P.HORN[0] * sin(radians(a))) for a in (0, 90, 180, 270)])
    return solid(out.cut(rod("x", 3., x0 - 1, x2 + 1, 0., 0.))).translate(cq.Vector(0, P.AXIS_Y, 0))


def sleeve(h, z=P.RODS[0]):
    y0, y1 = P.sleeve_y(h)
    return solid(rod("y", P.SLEEVE_D / 2., y0, y1, P.ROD_X, z).cut(rod("y", P.BORE / 2., y0 - 1, y1 + 1, P.ROD_X, z)))


def holder(h=None):
    """Robonine's flange behind the servo: 20 mm, four 3.2 mm holes on a 14 mm circle, 7 mm bore."""
    x, y = P.SERVO_BACK, P.AXIS_Y
    out = box(x - 3., x, y - 9., y + 34.5, -12., 12.).fuse(rod("x", 10., x - 10., x - 2.9, y, 0.))
    cuts = [rod("x", 3.5, x - 11., x + 1, y, 0.)]
    cuts += [rod("x", 1.6, x - 11., x + 1, y + P.HORN[0] * cos(a), P.HORN[0] * sin(a)) for a in (pi / 4, 3 * pi / 4, 5 * pi / 4, 7 * pi / 4)]
    cuts += [rod("x", 1.1, x - 4., x + 1, y + v, z) for v in (32.8,) for z in (-10.25, 10.25)]
    return solid(out.cut(*cuts))


def servo(h=None):
    """STS3215 envelope measured from the STEP in the Robonine assembly, with the horn."""
    y = P.AXIS_Y
    return solid(box(P.SERVO_BACK, P.SERVO_FACE - .01, y - 10.11, y + 35.12, -12.37, 12.37).fuse(
        box(P.SERVO_FACE - .02, P.SERVO_FACE + 1.1, y + 8.97, y + 34.3, -7., 7.), rod("x", 9.6, P.SERVO_FACE - 1.3, P.GEAR[0], y, 0.)))


@lru_cache(maxsize=None)
def build(name, hand):
    h = P.HANDS[hand]
    if name.startswith("rack_"):
        return rack(h, 1 if name[-1] == "l" else -1)
    return globals()[name](h)


def placed(hand, opening=0., give=0.):
    """Every body of the hand as (label, part, solid) with the tips ``opening`` apart and pushed in by ``give``."""
    h, q = P.HANDS[hand], opening / 2.
    y = P.AXIS_Y
    turned = build("pinion", hand).rotate(cq.Vector(0, y, 0), cq.Vector(1, y, 0), -q / P.R_PITCH * 180. / pi)
    out = [("frame", "frame", build("frame", hand)), ("pinion", "pinion", turned), ("servo", "servo", build("servo", hand)),
           ("holder", "holder", build("holder", hand))]
    for s in (1, -1):
        z = s * (P.RACK_BACK + P.BEARING[0] / 2.)
        out.append((f"bearing{s:+d}", "bearing", rod("x", P.BEARING[0] / 2., 102., 105., y, z).cut(rod("x", 1.5, 101., 106., y, z))))
        for r in P.RODS:
            a = -P.half(h) + 1.5
            out.append((f"rod{s * r:+.0f}", "rod", rod("y", P.ROD_D / 2., a, a + P.rod_length(h), P.ROD_X, s * r)))
    for key, side in (("l", 1), ("r", -1)):
        rows = [(n, n, build(n, hand)) for n in ("finger", "face", "skin")]
        rows.append(("cartridge", "cartridge", cartridge(give=give) if give else build("cartridge", hand)))
        rows += [("rack", "rack_" + key, build("rack_" + key, hand))]
        rows += [("sleeve+", "sleeve", build("sleeve", hand)), ("sleeve-", "sleeve", sleeve(h, -P.RODS[1]))]
        rows += [(n, n, build(n, hand).translate(cq.Vector(-give, 0, 0))) for n in ("toe", "cap")]
        for label, part, item in rows:
            item = item if side > 0 else opposite(item)
            out.append((f"{key}.{label}", part, item.translate(cq.Vector(0, side * q, 0))))
    return out


# --- fit coupons: print these first. One, two and three dots mark growing clearance. ----------------------
def dots(n, x, y, z):
    return [cq.Solid.makeCylinder(.9, .6, cq.Vector(x + 2.6 * i, y, z), cq.Vector(0, 0, 1)) for i in range(n)]


def coupon_bores():
    """Rod bores 6.0 to 6.3 and sleeve seats 9.0 to 9.2, printed upright like the real ones."""
    out = box(0, 94, 0, 15, 0, 12)
    for i, d in enumerate((6., 6.1, 6.2, 6.3)):
        out = out.cut(rod("z", d / 2., -1, 13, 8. + 12. * i, 6.)).fuse(*dots(i + 1, 4. + 12. * i, 12.8, 11.99))
    for i, d in enumerate((9., 9.1, 9.2)):
        out = out.cut(rod("z", d / 2., -1, 13, 57. + 14. * i, 6.)).fuse(*dots(i + 1, 53. + 14. * i, 12.8, 11.99))
    return solid(out)


def coupon_mesh():
    """A post for a pinion and a ledge at the true distance behind the rack."""
    y = P.RACK_BACK + .05
    return solid(box(-22, 22, -13, y + 4, 0, 3).fuse(rod("z", 2.95, 2.9, 9, 0., 0.), box(-22, 22, y, y + 4, 2.9, 7)))


def flat(piece, x0):
    """Lay a part modelled along x on the bed."""
    return piece.translate(cq.Vector(-x0, 0, 0)).rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), -90.).rotate(
        cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), -90.)


def coupons():
    out = dict(coupon_bores=coupon_bores(), coupon_mesh=coupon_mesh())
    for i, play in enumerate((.10, .15, .25), 1):
        gear = pinion(play=play, hub=False).translate(cq.Vector(0, -P.AXIS_Y, 0))
        out[f"coupon_gear{i}"] = solid(flat(gear, P.GEAR[1]).fuse(*dots(i, -2.6, 5.2, 5.09)))
        bar = rack(P.BROAD, 1, play, ends=(P.AXIS_Y - 15.9, P.AXIS_Y + 15.9)).translate(cq.Vector(0, -P.AXIS_Y, 0))
        out[f"coupon_rack{i}"] = solid(flat(bar, P.RACK[0]).fuse(*dots(i, -2.6, 14.2, 4.49)))
    out["coupon_toe"] = toe(width=20.)
    for i, c in enumerate((0., .1, .2), 1):
        out[f"coupon_cap{i}"] = cap(width=20. - 2. * i, clear=c)   # 18, 16 and 14 mm long, so they can be told apart
    out["coupon_spring07"], out["coupon_spring09"] = cartridge(thick=.7), cartridge(thick=.9)
    out["coupon_pocket"] = solid(finger(P.SLIM).intersect(box(P.HEEL + 2., P.HEEL_END, -1, 20, -40, 40)))
    out["coupon_horn"] = solid(rod("z", 11., 0, 3, 0., 0.).cut(rod("z", 3., -1, 4, 0., 0.), *[
        rod("z", P.HORN[1] / 2., -1, 4, P.HORN[0] * cos(a), P.HORN[0] * sin(a)) for a in (0, pi / 2, pi, 3 * pi / 2)]))
    return out


GEARS = "gear n turns on the post of coupon_mesh with rack n between it and the ledge. Take the smallest n that runs free: GEAR_PLAY .10, .15, .25"
SPRINGS = "push the toe end 3 mm against kitchen scales. Expected {:.1f} N; the part needs 4.2 N, so interpolate BLADE_T"
# coupon: (material, side on the bed, what to try and which parameter it settles)
COUPONS = {
    "coupon_bores": ("petg", "z-", "the 6 mm rod must slide without rattling: BORE 6.0 to 6.3. The large holes take a printed sleeve: finger() uses 9.1"),
    "coupon_mesh": ("petg", "z-", "post and ledge for the gear and rack coupons"),
    "coupon_horn": ("petg", "z-", "the servo horn must line up with all four holes: HORN"),
    "coupon_toe": ("petg", "z-", "carries the cap coupons"),
    **{f"coupon_{k}{i}": ("petg", "z-", GEARS) for k in ("gear", "rack") for i in (1, 2, 3)},
    **{f"coupon_cap{i}": ("tpu", "z-", "slides onto coupon_toe by hand and stays in its groove: clear 0, .1, .2 in cap()") for i in (1, 2, 3)},
    "coupon_spring07": ("petg", "y-", SPRINGS.format(4.2 * (.7 / P.BLADE_T)**3)),
    "coupon_spring09": ("petg", "y-", SPRINGS.format(4.2 * (.9 / P.BLADE_T)**3)),
    "coupon_pocket": ("petg", "y+", "either spring must slide in it freely and without tilting: SLIDE")}
