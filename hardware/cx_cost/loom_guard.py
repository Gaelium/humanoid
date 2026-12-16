"""cxloom03. Fixed-radius exits, guarded volumes and alternative computer locations.

Passive design screen only. No data acquisition, integration or hardware I/O.
Positions in mm in the outboard base frame. Positive Y shown, mirror for B.
"""
import json
from itertools import combinations
from math import asin, ceil, cos, pi, sin, sqrt

import numpy as np
from scipy.spatial import cKDTree

from . import harness_fit as fit

# Name, incoming x, OD, chosen bend radius, reference radius at fixed exit.
# TKD even meets its nominal 7.5D moving screen for these short runs.
RUNS = [
    ("signals", -235., .290*25.4, 85., 2.90*25.4),
    ("brake", -225.6, 7., 75., 52.5),
    ("elbow", -216.2, 7., 65., 52.5),
    ("shoulder", -206.8, 7., 55., 52.5),
    ("power", -196.15, .339*25.4*1.1, 43., 4*.339*25.4*1.1),
]
PITCH = .25       # maximum sample spacing measured along each arc
STANDOFF = 225.   # translated upward from the unguarded bracket
RELIEF = 30.
OUT = -15.
LINE = 182.
# Static protected areas, then the translating exit from the vertical slot.
GUARDS = {
    "rear": [-255.5, 13.5, 240, -174.5, 256.5, 1690],
    "turn": [-174.5, 170, 240, -155, 230, 1480],
    "cover": [-155, 170, 240, -43, 202, 1480],
    "post": [-102, 205, 70, -38, 265, 1400],
    "return": [-150, 212, 35, -104, 258, 1375],
}
SLOT = [-43, 171, 100, -5, 201, 166]  # local z from the carriage
COMPUTERS = {
    "portrait": [-164, -160, 233, -104, 160, 653],
    "landscape": [-164, -210, 233, -104, 210, 553],
    "flat": [-194, -160, 233, 226, 160, 293],
    "compact_flat": [-164, -150, 233, 226, 150, 293],
}


def points(run):
    """Straight exit, vertical quarter turn, horizontal turn, straight finish."""
    _, start, _, radius, _ = run
    angle = pi/4 + asin(((235-LINE)/radius-1)/sqrt(2))
    direction = np.array([cos(angle), -sin(angle), 0.])
    down = np.array([0., 0., -1.])
    end = np.array([start, 235., STANDOFF])
    def grid(length):
        return np.linspace(0., length, ceil(length/PITCH)+1)[:, None]

    a = end + grid(RELIEF)*down
    u = grid(radius*pi/2)/radius
    b = a[-1] + radius*(np.sin(u)*down + (1-np.cos(u))*direction)
    v = grid(radius*angle)/radius - angle
    left = np.array([sin(angle), cos(angle), 0.])
    c = b[-1] + radius*left + radius*np.column_stack((np.sin(v), -np.cos(v), np.zeros_like(v)))
    if abs(c[-1, 1]-LINE) > 1.e-8:
        raise ArithmeticError("Exit misses common lane")
    finish = OUT-c[-1, 0]
    d = c[-1] + grid(finish)*np.array([1., 0., 0.])
    return np.concatenate((a, b[1:], c[1:], d[1:])), RELIEF+radius*(pi/2+angle)+finish


def corridor(path, diameter, wall=2.):
    """Check every part of a ball against the Y/Z limits of each touched X slab.

    Inflate for half the maximum arclength between samples by the triangle
    inequality. Use the lowest/highest lift for fixed outer walls.
    """
    reach = diameter/2 + wall + PITCH/2
    x, y, z = path.T
    gap = dict(back=float(x.min()-reach-GUARDS["rear"][0]), nose=float(SLOT[3]-reach-x.max()))
    for name in ("rear", "turn", "cover", "slot"):
        l, w, h, r, p, t = SLOT if name == "slot" else GUARDS[name]
        keep = (x+reach >= l) & (x-reach <= r)
        if name != "slot":
            h -= 170
            t -= 1300
        gap[name] = float(min(y[keep].min()-w, p-y[keep].max(), z[keep].min()-h, t-z[keep].max())-reach)
    # A 20 mm support arm lies at +80..100 and approaches the foot.
    gap["beam"] = float(z.min()-reach-100.)
    return gap


def static_gaps():
    """Axis gaps. Touching walls of adjacent parts of the same guard are joined."""
    fixed = dict(deck=[-261, -180, 83, 231, 180, 223],
                 tie=[-85, -263, 195, -45, 263, 215],
                 caster=[-262, -52, 0, -158, 52, 104],
                 tire=[75, 130, 0, 245, 300, 170],
                 riser=[-78, 222, 1365, -52, 248, 1497])
    gaps = {}
    for a, box in GUARDS.items():
        for b, other in fixed.items():
            if a == "post" and b in ("riser", "tie"):
                continue  # mounting faces require local relief
            gaps[f"{a}-{b}"] = float(fit.margins(np.array(box), np.array(other)))
    for a, b in combinations(GUARDS, 2):
        if (a, b) not in (("rear", "turn"), ("turn", "cover")):
            gaps[f"{a}-{b}"] = float(fit.margins(np.array(GUARDS[a]), np.array(GUARDS[b])))
    for a, box in COMPUTERS.items():
        for b, other in {**fixed, **GUARDS}.items():
            gaps[f"{a}-{b}"] = float(fit.margins(np.array(box), np.array(other)))
    return gaps


def report():
    centerlines, results, separation = {}, {}, {}
    for run in RUNS:
        name, _, od, radius, minimum = run
        path, length = points(run)
        centerlines[name] = path
        results[name] = dict(end_mm=path[-1].tolist(), length_mm=float(length),
                             radius_slack_mm=radius-minimum,
                             enclosure_slack_mm=corridor(path, od))
    for a, b in combinations(RUNS, 2):
        tree = cKDTree(centerlines[a[0]])
        nearest = tree.query(centerlines[b[0]], workers=1)[0].min()
        # Each point lies within PITCH/2 of one sampled center.
        separation[a[0]+"-"+b[0]] = float(nearest - (a[2]+b[2])/2 - PITCH)
    gaps = static_gaps()
    return dict(batch="cxloom03", runs=results, separation_lower_mm=separation,
                lowest_static_mm={k: min(v for name, v in gaps.items() if name.startswith(k+"-"))
                                  for k in (*GUARDS, *COMPUTERS)},
                conflicts={name: gap for name, gap in gaps.items() if gap <= 0},
                peak_channel_z_mm=float(fit.envelopes(np.array([1300.]), False)["loop"][0, 5]) + STANDOFF-fit.MOUNT)


if __name__ == "__main__":
    print(json.dumps(report(), indent=2))
