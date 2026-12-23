"""CadQuery solids of the hand, in the hand frame of params.py (mm). Finger parts are the +y finger, closed.

  /path/to/cad/python -B -m hardware.hand.export     builds everything; this module writes nothing

Gear flanks come from robot/tooth.py, whose clearance was checked phase by phase. The box, solid and coupon
habits follow hardware/cx_gripper/model.py. Robonine published STEP and STL only, so the frame, the four-rod
guide and the fingers are modelled anew from its principle and measurements. See NOTICE. The palm is new.
"""
from functools import lru_cache
from math import cos, pi, radians, sin

import cadquery as cq

from robot import tooth

from . import params as P

# part: (material, count per hand, side that lies on the print bed)
PARTS = {
    "palm": ("petg", 1, "x-"), "frame": ("petg", 1, "x-"), "keeper": ("petg", 1, "y-"), "finger": ("petg", 2, "y+"),
    "face": ("petg", 2, "y+"), "skin": ("tpu", 2, "y+"), "cartridge": ("petg", 2, "y-"), "toe": ("petg", 2, "z-"),
    "cap": ("tpu", 2, "z-"), "rack_l": ("petg", 1, "x+"), "rack_r": ("petg", 1, "x+"), "pinion": ("petg", 1, "x+"),
    "sleeve": ("petg", 4, "z-")}
BOUGHT = ("servo", "rod", "bearing", "screw", "gears")
# screw head: (radius, height). Low button and socket heads by ISO 7380 and ISO 4762, 90 degree countersunk by ISO 10642
HEAD = dict(button3=(2.85, 1.65), button25=(2.35, 1.5), socket3=(2.75, 3.), flat3=(3., 1.7), tap2=(2., 1.4), flat5=(4.65, 2.8))
SERVO_HOLES = (29., 10.25), (29., -10.25), (8.3, 10.25)     # from the shaft, seen on a servo that looks along +x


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
    c = P.CASE_CLEAR                                                # servo case and its raised patch
    y0, y1 = P.AXIS_Y - 10.11 - c, P.AXIS_Y + 35.12 + c
    cuts += [box(x0 - 1, P.SERVO_FACE, y0, y1, -12.37 - c, 12.37 + c), box(x0 - 1, P.SERVO_FACE + 1.25, P.AXIS_Y + 8.97 - c, y1, -7. - c, 7. + c)]
    for y, z in SERVO_HOLES:
        cuts += [rod("x", 1.1, x0 - 1, x1 + 1, P.AXIS_Y + y, z), rod("x", 2.3, x1 - 3., x1 + 1, P.AXIS_Y + y, z)]
    for s in (1, -1):
        for z in P.RODS:                                            # blind on the -y side, open on the other
            cuts.append(rod("y", P.ROD_HOLE / 2., -w + 1.5, w + 1, P.ROD_X, s * z))
        cuts.append(rod("y", P.THREAD3 / 2., inner - 1, w + 1, P.KEEPER_AT[0], s * P.KEEPER_AT[1]))
        y, z = P.palm_screws(h)
        cuts += [rod("x", 1.7, x0 - 1, x1 + 1, s * y, t * z) for t in (1, -1)]
    for y0, y1 in ((-inner + 9., -29.), (35.5, inner - 9.)):        # lighter beside the servo
        cuts.append(box(x0 - 1, x1 + 1, y0, y1, -15., 15.))
    reach = max(-P.rack_y(h, 1)[0], h.opening / 2. + P.rack_y(h, -1)[1])
    if reach > inner - .5:                                          # the racks run into the side walls
        for s in (1, -1):
            cuts += [box(P.RACK[0] - .5, P.RACK[1] + .5, *sorted((s * (inner - 1), s * (w + 1))), *sorted((t * 8.5, t * (P.RACK_BACK + .5))))
                     for t in (1, -1)]
    out = out.cut(*cuts)
    for s in (1, -1):
        z = s * bearing_z()
        out = out.fuse(rod("x", 2.5, x1 - .01, P.RACK[0] + .4, P.AXIS_Y, z)).cut(rod("x", P.THREAD3 / 2., x0 - 1, x1 + 5, P.AXIS_Y, z))
    return solid(out)


def bearing_z():
    return P.RACK_BACK + P.BEARING_GAP + P.BEARING[0] / 2.


def keeper(h):
    """Closes the open ends of the four rods."""
    w, (x, z) = P.half(h), P.KEEPER_AT
    return solid(box(x - 2.9, P.FRONT, w, w + P.KEEPER, -24., 24.).cut(*[rod("y", 1.7, w - 1, w + 4, x, s * z) for s in (1, -1)]))


def palm(h):
    """One printed part: seats for both roll servos on the back plate, the axle boss, and bars for the four frame screws.
    Open to the front, where the frame closes it. Printed on its back plate, without supports."""
    x0, x1, x2, x3 = P.PALM
    w, (lo, hi), f, t, c = P.PALM_Y, P.PALM_Z, P.half(h), 3., P.CASE_CLEAR
    radius, boss, end = P.AXLE
    parts = [box(x0, x1, -w, w, lo, hi), box(x1 - .01, x2, -w, w, hi - t, hi), box(x1 - .01, x2, -w, w, lo, lo + t),
             box(x1 - .01, x2, w - P.PALM_WALL, w, lo, hi), box(x1 - .01, x2, -w, P.PALM_WALL - w, lo, hi), rod("x", boss, x1 - .01, end, 0., 0.)]
    for s, z in ((1, hi), (-1, -lo)):                               # bars, with 45 degree slopes below them on the printer
        line = [(x2 - 1. - (z - t - 17.) - 3., s * (z - .5)), (x2 - 4. - (z - t - 17.), s * (z - t)), (x2 - 4., s * 17.), (x3, s * 17.),
                (x3, s * P.SPAN), (x2 + P.SPAN - z, s * P.SPAN), (x2, s * z), (x2 - 1., s * (z - .5))]
        parts.append(cq.Workplane("XZ", origin=(0, f, 0)).polyline(line).close().extrude(2. * f).val())
    cuts = [rod("x", radius + .05, x0 - 1, end - 4., 0., 0.), rod("x", 2.7, x0, end + 1, 0., 0.),
            cq.Solid.makeCone(2.5, 5.3, 2.8, cq.Vector(end - 2.8, 0, 0), cq.Vector(1, 0, 0))]
    y, z = P.palm_screws(h)
    for s in (1, -1):
        at = s * P.ROLL_Y
        near, step, far = at - s * (10.11 + c), at + s * (8.97 - c), at + s * (35.12 + c)
        cuts += [rod("x", P.HORN[2] / 2., x0 - 1, x1 + 1, at, 0.), box(P.ROLL_FACE, x1 + 1, *sorted((near, far)), -12.37 - c, 12.37 + c),
                 box(P.ROLL_FACE - 1.25, x1 + 1, *sorted((step, far)), -7. - c, 7. + c)]
        for v, u in SERVO_HOLES:
            cuts += [rod("x", 1.1, x0 - 1, x1 + 1, at + s * v, -s * u), rod("x", 2.3, x0 - 1, x0 + 3., at + s * v, -s * u)]
        for r in (1, -1):
            cuts += [rod("x", 1.7, x2 - 5., x3 + 1, s * y, r * z), box(*P.NUT, s * y - 2.8, s * y + 2.8, *sorted((r * (z - 3.2), r * 30.)))]
        cuts.append(box(57., 79., *sorted((s * (w - 6), s * (w + 1))), -11., 11.))
        cuts += [box(57., 79., *sorted((s * a, s * (a + 27.))), -30., 30.) for a in (5., 40.)]      # cables, screwdriver, weight
    return solid(parts[0].fuse(*parts[1:]).cut(*cuts))


def screws(h):
    """y of the two M2.5 screws that hold a rack, and |z|: midway between tooth root and back."""
    return (3.6, h.root - 3.1), (11.25 + P.RACK_BACK) / 2.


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
    for z in (up, -down):                                           # the sleeve stops at a ledge, the rod passes it
        cuts += [rod("y", P.SEAT / 2., 0., t - P.LEDGE, P.ROD_X, z), rod("y", P.ROD_D / 2. + .7, 0., t + 1, P.ROD_X, z)]
    cuts += [rod("x", P.THREAD25 / 2., P.LEG[0] - 1, P.LEG[1] + .1, y, screws(h)[1]) for y in screws(h)[0]]
    cuts += [rod("y", P.THREAD3 / 2., 0., t + 1, 139., z) for z in (-20., 20.)]
    cuts += [rod("y", P.THREAD3 / 2., 0., 10.5, 131., z) for z in (-20., 20.)]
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
    for z in (-16., 16.):                                           # M3 nuts drop in from outside and lie on a flat
        cuts += [box(163.6 - give, 166.1 - give, mid - 2.8, y1 + 1, z - 3.25, z + 3.25), rod("x", 1.7, 162. - give, 168., mid, z)]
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


def cap(h=None, width=P.TOE_WIDTH, clear=P.CAP_CLEAR):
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
    if ends is None:                                                # recessed heads, and the timing mark on the front
        ys, z = screws(h)
        for y in ys:
            out = out.cut(rod("x", 1.4, P.RACK[0] - 1, P.RACK[1] + 1, y, z), rod("x", 2.6, P.RACK[0] - 1, P.RACK[0] + 1.6, y, z))
        out = out.cut(rod("x", 1., P.RACK[1] - .6, P.RACK[1] + 1, mesh - P.MARK * P.PITCH, z))
    return solid(out)


def horn_pins(x0, x1):
    return [rod("x", 1.4, x0, x1, P.HORN[0] * cos(radians(a)), P.HORN[0] * sin(radians(a))) for a in (0, 90, 180, 270)]


def pinion(h=None, play=P.GEAR_PLAY, hub=True):
    """Four M3x4 set screws stand 1.5 mm out of the horn's own threads and carry the torque. The servo's middle screw, M3x8
    here, clamps the gear and the horn together."""
    x0, x1, x2 = P.GEAR
    out = extrude(tooth.pinion(play, 12), x1, x2)
    if not hub:
        return solid(out.cut(rod("x", 3., x0 - 1, x2 + 1, 0., 0.))).translate(cq.Vector(0, P.AXIS_Y, 0))
    out = out.fuse(rod("x", 10., x0, x1 + .01, 0., 0.)).cut(*horn_pins(x0 - 1, x0 + 3.))
    out = out.cut(rod("x", 1.7, x0 - 1, x2 + 1, 0., 0.), rod("x", 3.2, x0 + 2.5, x2 + 1, 0., 0.))
    turned = P.MARK * P.PITCH / P.R_PITCH                           # these two teeth meet the marked gaps of the racks
    for a in (pi / 2. + turned, 3. * pi / 2. + turned):
        out = out.cut(rod("x", 1., x2 - .6, x2 + 1, 6.4 * cos(a), 6.4 * sin(a)))
    return solid(out).translate(cq.Vector(0, P.AXIS_Y, 0))


def sleeve(h, z=P.RODS[0], bore=P.BORE, ends=None):
    y0, y1 = ends or P.sleeve_y(h)
    out = rod("y", P.SLEEVE_D / 2., y0, y1, P.ROD_X, z).cut(rod("y", bore / 2., y0 - 1, y1 + 1, P.ROD_X, z))
    low = z - P.SLEEVE_D / 2.
    return solid(out.cut(box(P.ROD_X - 9, P.ROD_X + 9, y0 - 1, y1 + 1, low - 1, low + P.FLAT)))


def servo(h=None):
    """STS3215 envelope measured from the STEP in the Robonine assembly, with the horn."""
    y = P.AXIS_Y
    return solid(box(P.SERVO_BACK, P.SERVO_FACE - .01, y - 10.11, y + 35.12, -12.37, 12.37).fuse(
        box(P.SERVO_FACE - .02, P.SERVO_FACE + 1.1, y + 8.97, y + 34.3, -7., 7.), rod("x", 9.6, P.SERVO_FACE - 1.3, P.GEAR[0], y, 0.)))


def roll_servo(side):
    """The same servo turned round, so that it looks back at the wrist, on the +y or -y side of the palm."""
    x, y = P.ROLL_FACE + P.SERVO_FACE, side * P.ROLL_Y
    item = servo().translate(cq.Vector(0, -P.AXIS_Y, 0)).rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0) if side > 0 else cq.Vector(0, 0, 1), 180.)
    return item.translate(cq.Vector(x, y, 0))


def roll_gears():
    """Room for the wheel on the wrist spindle and both roll pinions. They belong to the wrist and are not designed here."""
    a, b = P.ROLL_GEAR
    out = rod("x", P.ROLL_TIP[0], a, b, 0., 0.).fuse(*[rod("x", P.ROLL_TIP[1], a, b, s * P.ROLL_Y, 0.) for s in (1, -1)])
    return solid(out.cut(rod("x", P.AXLE[0], a - 1, b + 1, 0., 0.)))


def screw(kind, length, core, at, way):
    """Head and core of a screw whose head rests on ``at`` and whose tip points along ``way``. A flat head ends at ``at``."""
    (r, tall), at, way = HEAD[kind], cq.Vector(*at), cq.Vector(*way)
    shank = cq.Solid.makeCylinder(core / 2., length, at, way)
    if kind.startswith("flat"):
        return solid(shank.fuse(cq.Solid.makeCone(r, core / 2., tall, at, way)))
    return solid(shank.fuse(cq.Solid.makeCylinder(r, tall, at + way * -tall, way)))


def fixed_screws(h):
    x1, (y, z) = P.PLATE[1], P.palm_screws(h)
    out = [screw("socket3", 12., 2.4, (x1, s * y, t * z), (-1, 0, 0)) for s in (1, -1) for t in (1, -1)]
    out += [screw("button3", 10., 2.4, (105., P.AXIS_Y, s * bearing_z()), (-1, 0, 0)) for s in (1, -1)]
    out += [screw("button3", 6., 2.4, (P.KEEPER_AT[0], P.half(h) + P.KEEPER, s * P.KEEPER_AT[1]), (0, -1, 0)) for s in (1, -1)]
    return out


def case_screws(side=0):
    """The servo's own self-tapping screws, 2 x 6 mm, for the jaw servo (0) or a roll servo (1, -1). They end 4 mm inside the case."""
    if side:
        return [screw("tap2", 6., 1.6, (P.PALM[0] + 3., side * (P.ROLL_Y + y), -side * z), (1, 0, 0)) for y, z in SERVO_HOLES]
    return [screw("tap2", 6., 1.6, (P.PLATE[1] - 3., P.AXIS_Y + y, z), (-1, 0, 0)) for y, z in SERVO_HOLES]


def finger_screws(h):
    """Rack screws and face screws. M3x8 at x 131 ends in the finger, M3x12 at x 139 stands 1 mm out of the slim one."""
    ys, z = screws(h)
    out = [screw("button25", 8., 2., (P.RACK[0] + 1.6, y, z), (1, 0, 0)) for y in ys]
    return out + [screw("flat3", n, 2.4, (x, P.SKIN + .1, z), (0, 1, 0)) for x, n in ((131., 8.), (139., 12.)) for z in (-20., 20.)]


def toe_screws():
    mid = P.SKIN + P.FACE + P.SLIDE + P.BLADE_B / 2.
    return [screw("button3", 8., 2.4, (P.TOE, mid, z), (-1, 0, 0)) for z in (-16., 16.)]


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
           ("keeper", "keeper", build("keeper", hand)), ("palm.palm", "palm", build("palm", hand)), ("palm.gears", "gears", roll_gears())]
    out += [(f"palm.servo{s:+d}", "servo", roll_servo(s)) for s in (1, -1)]
    out += [(f"screw{i}", "screw", s) for i, s in enumerate(fixed_screws(h))]
    out += [(f"case{i}", "screw", s) for i, s in enumerate(case_screws())]
    out += [(f"palm.case{t:+d}{i}", "screw", s) for t in (1, -1) for i, s in enumerate(case_screws(t))]
    out.append(("palm.axle", "screw", screw("flat5", 12., 4., (P.AXLE[2], 0, 0), (-1, 0, 0))))
    for s in (1, -1):
        z = s * bearing_z()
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
        rows += [(f"screw{i}", "screw", s) for i, s in enumerate(finger_screws(h))]
        rows += [(f"toescrew{i}", "screw", s.translate(cq.Vector(-give, 0, 0))) for i, s in enumerate(toe_screws())]
        for label, part, item in rows:
            item = item if side > 0 else opposite(item)
            out.append((f"{key}.{label}", part, item.translate(cq.Vector(0, side * q, 0))))
    return out


# --- fit coupons: print these first. One to four dots or notches mark growing clearance. ------------------
def dots(n, x, y, z):
    return [cq.Solid.makeCylinder(.9, .6, cq.Vector(x + 2.6 * i, y, z), cq.Vector(0, 0, 1)) for i in range(n)]


SEATS, BORES, PLAYS = (9., 9.1, 9.2), (6.1, 6.2, 6.3, 6.4), (.10, .15, .25)


def coupon_seats():
    """Three sleeve seats with their ledge, printed upright like the ones in the finger."""
    out = box(0, 46, 0, 15, 0, 14)
    for i, d in enumerate(SEATS):
        x = 8. + 15. * i
        out = out.cut(rod("z", d / 2., P.LEDGE, 15, x, 6.), rod("z", P.ROD_D / 2. + .7, -1, 15, x, 6.)).fuse(*dots(i + 1, x - 4., 12.8, 13.99))
    return solid(out)


def coupon_sleeve(i):
    """20 mm of sleeve, printed lying down like the real one. Notches in the end count the bores."""
    out = sleeve(P.BROAD, 0., BORES[i], (0., 20.)).translate(cq.Vector(-P.ROD_X, 0, 0))
    return solid(out.cut(*[box(-.4, .4, -1, .8, 0., 9.).rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), 30. * k - 15. * i) for k in range(i + 1)]))


def coupon_mesh():
    """A post for a gear coupon and a ledge at the true distance behind the rack."""
    y = P.RACK_BACK + P.BEARING_GAP
    return solid(box(-22, 22, -13, y + 4, 0, 3).fuse(rod("z", 2.85, 2.9, 9, 0., 0.), box(-22, 22, y, y + 4, 2.9, 7)))


def coupon_frame():
    """Cut from the real slim frame and printed the same way up: servo seat with its three screw holes, one bearing post, and a piece
    of side wall with two lying rod holes and a keeper screw. Two ledges carry a rack coupon at its height."""
    whole, h = build("frame", "slim"), P.SLIM
    seat = whole.intersect(box(90., 130., P.AXIS_Y - 13., P.AXIS_Y + 38., -14.5, P.SPAN))
    w = P.half(h)
    wall = whole.intersect(box(90., 130., w - h.wall, w, 5., P.SPAN)).translate(cq.Vector(0, P.AXIS_Y + 38. - w + h.wall - .01, 0))
    top = P.RACK[0] - .2
    ledges = [box(P.PLATE[1] - .01, top, P.AXIS_Y + y, P.AXIS_Y + y + 5.5, 13., 18.) for y in (-10.5, 5.)]
    return solid(seat.fuse(wall, *ledges))


def coupon_horn():
    """The hub of the pinion alone."""
    return solid(rod("x", 10., 0., 4.5, 0., 0.).cut(rod("x", 1.7, -1, 6, 0., 0.), rod("x", 3.2, 2.5, 6, 0., 0.), *horn_pins(-1, 3.)))


def flat(piece, x0):
    """Lay a part modelled along x on the bed."""
    return piece.translate(cq.Vector(-x0, 0, 0)).rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), -90.).rotate(
        cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), -90.)


def coupons():
    out = dict(coupon_frame=coupon_frame(), coupon_horn=coupon_horn(), coupon_mesh=coupon_mesh(), coupon_seats=coupon_seats())
    out.update({f"coupon_sleeve{i + 1}": coupon_sleeve(i) for i in range(len(BORES))})
    for i, play in enumerate(PLAYS, 1):
        gear = pinion(play=play, hub=False).translate(cq.Vector(0, -P.AXIS_Y, 0))
        out[f"coupon_gear{i}"] = solid(flat(gear, P.GEAR[1]).fuse(*dots(i, -2.6, 5.2, P.GEAR[2] - P.GEAR[1] - .01)))
        bar = rack(P.BROAD, 1, play, ends=(P.AXIS_Y - 15.9, P.AXIS_Y + 15.9)).translate(cq.Vector(0, -P.AXIS_Y, 0))
        out[f"coupon_rack{i}"] = solid(flat(bar, P.RACK[0]).fuse(*dots(i, -2.6, 14.6, P.RACK[1] - P.RACK[0] - .01)))
    out["coupon_toe"] = toe(width=20.)
    for i, c in enumerate((0., .1, .2), 1):
        out[f"coupon_cap{i}"] = cap(width=20. - 2. * i, clear=c)   # 18, 16 and 14 mm long, so they can be told apart
    out["coupon_spring07"], out["coupon_spring09"] = cartridge(thick=.7), cartridge(thick=.9)
    out["coupon_pocket"] = solid(finger(P.SLIM).intersect(box(P.HEEL + 2., P.HEEL_END, -1, 20, -40, 40)))
    out["coupon_face"] = face(P.SLIM)
    return out


GEARS = "gear n turns on the post of coupon_mesh with rack n between it and the ledge. Take the smallest n that runs free: GEAR_PLAY .10, .15, .25"


def spring_text(thick):
    low = P.K_TIP * P.GIVE * (thick / P.BLADE_T)**3
    g = 1000. / 9.81
    return (f"push the toe end 3 mm in against kitchen scales. {low * g:.0f} g ({low:.1f} N) if the plastic is as soft as assumed, up to "
            f"{1.37 * low * g:.0f} g ({1.37 * low:.1f} N) if it is as stiff as its data sheet says. E_PETG = {P.E_PETG:.0f} x reading / {low * g:.0f} g")


# coupon: (material, side on the bed, what to try and which parameter it settles, bought parts it needs)
COUPONS = {
    "coupon_frame": ("petg", "x-", "the servo drops into its seat and three of its own screws bite; both rods push in and out by hand; the bearing "
                     "turns; rack 1 to 3 slides on the two ledges between the bearing and the gear on the servo", "servo with horn, 6 mm tube, 683ZZ, M3x10"),
    "coupon_horn": ("petg", "x-", "four M3x4 set screws, turned through the horn until 1.5 mm stand out, enter all four holes: HORN",
                    "servo horn, M3x4 set screws"),
    "coupon_mesh": ("petg", "z-", "post and ledge for the gear and rack coupons", ""),
    "coupon_seats": ("petg", "z-", "a coupon sleeve pushes in by hand and stays: SEAT 9.0, 9.1, 9.2 by dots", ""),
    **{f"coupon_sleeve{i}": ("petg", "z-", "slides along the tube without rattling. Smallest that runs free: BORE 6.1, 6.2, 6.3, 6.4 by notches",
                             "6 mm tube") for i in (1, 2, 3, 4)},
    "coupon_toe": ("petg", "z-", "carries the cap coupons", ""),
    **{f"coupon_{k}{i}": ("petg", "z-", GEARS, "") for k in ("gear", "rack") for i in (1, 2, 3)},
    **{f"coupon_cap{i}": ("tpu", "z-", "slides onto coupon_toe by hand and stays in its groove: clear 0, .1, .2 in cap()", "") for i in (1, 2, 3)},
    "coupon_spring07": ("petg", "y-", spring_text(.7), "kitchen scales"),
    "coupon_spring09": ("petg", "y-", spring_text(.9), "kitchen scales"),
    "coupon_pocket": ("petg", "y+", "with coupon_face screwed on, either spring slides freely and without tilting: SLIDE. An M3 screw bites in "
                      "its holes", "M3x8 and M3x12 countersunk"),
    "coupon_face": ("petg", "y+", "covers coupon_pocket; four countersunk heads end flush", "")}
