"""Outline of the toothed wheels of the wrist and the stress at the root of one tooth, without CAD: module 1, 20 degrees, cut from sheet by a laser. NOT RELEASED, all calculated.

The same involute as robot/tooth.py, for any number of teeth, with two things that a wheel for sale has and the first drawing had not: a round corner at the root, and more metal at the root of the
small wheel. SHIFT moves the teeth of the pinion outwards and those of its wheel inwards by the same amount, so both stay at the same distance from each other. That is usual where a pinion has few teeth.
"""
from math import acos, asin, atan, atan2, cos, hypot, pi, sin, sqrt, tan

ANGLE = pi / 9.             # 20 degrees


def half(teeth, play=0., shift=0., corner=.35, cuts=5, arc=4):
    """One flank from the middle of the gap to the tip: (radius, angle from the middle of the tooth). ``play`` in mm is what BOTH wheels of a pair lose together, each half of it, ``corner`` the radius
    at the root. Bought wheels have about .38."""
    r = teeth / 2.
    tip, root, base = r + 1. + shift, r - 1.25 + shift, r * cos(ANGLE)
    lean = (pi / 4. + shift * tan(ANGLE) - play / 4.) / r + tan(ANGLE) - ANGLE            # half angle of a tooth at the base circle
    middle = root + corner                                          # the corner is round about this radius
    turn = lean + asin(corner / middle)
    x, y = middle * cos(turn), middle * sin(turn)
    out = [(root, pi / teeth)]
    for i in range(arc + 1):
        t = turn - pi + (lean + pi / 2. - turn) * i / arc
        out.append((hypot(x + corner * cos(t), y + corner * sin(t)), atan2(y + corner * sin(t), x + corner * cos(t))))
    start, end = (sqrt(max(0., (q / base)**2 - 1.)) for q in (max(base, sqrt(middle**2 - corner**2)), tip))
    return out + [(base * sqrt(1. + u * u), lean - u + atan(u)) for u in (start + (end - start) * i / cuts for i in range(cuts + 1))]


def outline(teeth, play=0., shift=0., corner=.35, cuts=5):
    """The whole wheel as (x, y), a tooth on the first axis."""
    side = half(teeth, play, shift, corner, cuts)
    tooth = [(q, -b) for q, b in side] + [(side[-1][0], 0.)] + side[:0:-1]
    return [(q * cos(b + 2. * pi * k / teeth), q * sin(b + 2. * pi * k / teeth)) for k in range(teeth) for q, b in tooth]


def root(teeth, play=0., shift=0., corner=.35):
    """(MPa at the root for 1 N at the pitch circle on 1 mm of width, radius where, thickness of the tooth there, mm of the gap at the root). The outline that is cut, its whole force on the tip of ONE
    tooth, bending and pressure on plane sections, on the side that is pulled. No factor for the notch, for speed or for wear. With a sharp corner and
    no play it gives 2.53 for 44 teeth, Lewis' table 2.51."""
    side = half(teeth, play, shift, corner, 40, 20)
    line = sorted((q * cos(b), q * sin(b)) for q, b in side[1:])
    tip, narrow = side[-1]
    base = teeth / 2. * cos(ANGLE)
    lean = acos(base / tip) - narrow                                # the force against the tangent
    high, force, worst = base / cos(lean), 1. / cos(ANGLE), (0., 0., 0.)
    for (x0, y0), (x1, y1) in zip(line, line[1:]):
        for i in range(4):
            x, thick = x0 + (x1 - x0) * i / 4., 2. * (y0 + (y1 - y0) * i / 4.)
            if x < tip - .2:
                worst = max(worst, (6. * force * cos(lean) * (high - x) / thick**2 - force * sin(lean) / thick, x, thick))
    low = side[21]                                                  # where the corner ends and the flank begins
    return (*worst, 2. * low[0] * sin(pi / teeth - low[1]))
