"""The cables between hand and forearm: the free loop at the pitch axis through its whole travel. Calculated, nobody has bent one.

  python -m hardware.hand.loop              smallest bending radius, how far the loop stands out and what it pushes with, at every angle of the pitch joint

The bundle is taken as one elastic rod without weight whose ends are held in place and in direction: below by a cable tie on the mast of 'tray', which turns with the foot, above by the mouth of the spindle, where it stands
straight. Between them it takes the shape with the least bending. That shape scales with the length and not with the stiffness, so the radius does not depend on the wires, but the force does. Real wires have kept some
bend of their own, so a trial with the real bundle comes first: PAGE, wristcad.py. Frame: x forwards, z up, mm, from the crossing of pitch and yaw axis. wristcad.py draws the loop from curve().
"""
from functools import lru_cache
from math import cos, pi, radians, sin

import numpy as np

from . import wristparams as W

TRAVEL = 20., -103.         # degrees: how far the unit turns up in the drawing, export.swings(), and how far down the simulated joint goes
PIECES = 60
STIFF = 25., 250.           # N mm2, bending stiffness of one 20 AWG wire: strands of .08 mm that slide on each other, 22, and its silicone, 2; ten times that if they half stick. A guess, no page was found
WIRES = 2. + 5. * (1.3 / 1.9)**4                        # all wires of the bundle, counted in wires of 20 AWG: two of them, the data wire and four of the converter with 1.3 mm


def rod(start, first, end, last, long, guess):
    """Directions at the nodes of the rod with the least bending from ``start`` to ``end``, its first and last direction given, and the force at its ends for a stiffness of 1. Newton with the two end coordinates as constraints."""
    h, t, force, want = long / PIECES, guess.copy(), np.zeros(2), np.subtract(end, start)
    i, free = np.arange(PIECES), slice(1, PIECES)
    t[0], t[-1] = first, last
    for _ in range(200):
        mid = .5 * (t[1:] + t[:-1])
        c, s, d = np.cos(mid), np.sin(mid), np.diff(t) / h
        miss, slope = h * np.array([c.sum(), s.sum()]) - want, np.zeros(PIECES + 1)
        slope[1:] += d
        slope[:-1] -= d
        j, k = np.zeros((2, PIECES + 1)), np.zeros((PIECES + 1, PIECES + 1))
        for a, v in ((i, (-s, c)), (i + 1, (-s, c))):
            j[0, a] += .5 * h * v[0]
            j[1, a] += .5 * h * v[1]
        q = -(force[0] * c + force[1] * s) * h * .25
        k[i, i] += 1. / h + q
        k[i + 1, i + 1] += 1. / h + q
        k[i, i + 1] += q - 1. / h
        k[i + 1, i] += q - 1. / h
        step = -np.linalg.solve(np.block([[k[free, free], j[:, free].T], [j[:, free], np.zeros((2, 2))]]), np.concatenate([slope[free] + j[:, free].T @ force, miss]))
        big = abs(step[:-2]).max()
        share = min(1., .3 / max(big, 1e-9))
        t[free] += share * step[:-2]
        force += share * step[-2:]
        if big < 1e-9:
            return t, force
    raise RuntimeError("the loop finds no shape")


@lru_cache(maxsize=None)
def shapes(long=None, at=None, leaves=None):
    """{degrees of the pitch joint: (x and z of the middle of the bundle from the spindle down to the tie, smallest radius, force for a stiffness of 1)}. Each angle starts from the shape of the one before, as the real loop does."""
    long, (x, _, z), leaves = long or W.LOOP["long"], at or W.LOOP["at"], W.LOOP["leaves"] if leaves is None else leaves
    start, out = np.array([0., W.CROSS[0][0]]), {}
    first, guess = -pi / 2., None
    for deg in [*range(int(TRAVEL[0]), int(TRAVEL[1]), -3), int(TRAVEL[1])]:
        a = radians(deg)
        last = radians(leaves) + a - pi                             # it runs into the tie against the direction in which it leaves it
        end = np.array([x * cos(a) - z * sin(a), x * sin(a) + z * cos(a)])
        guess, force = rod(start, first, end, last, long, np.linspace(first, last, PIECES + 1) if guess is None else guess)
        mid = .5 * (guess[1:] + guess[:-1])
        points = np.vstack([start, start + np.cumsum(np.c_[np.cos(mid), np.sin(mid)], 0) * long / PIECES])
        out[deg] = points, long / PIECES / abs(np.diff(guess)).max(), float(np.hypot(*force))
    return out


def curve(deg=0):
    """x, y, z of the middle of the bundle at the angle of shapes() next to deg. It moves aside in its upper half: the spindle stands in the middle, the tie beside the bar, and the loop passes the bar when the hand hangs down."""
    every = shapes()
    points = every[min(every, key=lambda v: abs(v - deg))][0]
    s = np.minimum(1., np.linspace(0., 2., len(points)))
    return np.c_[points[:, 0], W.LOOP["at"][1] * s * s * (3. - 2. * s), points[:, 1]]


def main():
    print(__doc__.split("\n")[0])
    print(f"{W.LOOP['long']:.0f} mm of cable. The thickest wire is {max(W.COIL['wires'])} mm thick.")
    for deg, (points, r, force) in shapes().items():
        print(f"  pitch {deg:5d}: smallest radius {r:4.1f} mm, {r / max(W.COIL['wires']):4.1f} times the thickest wire, reaches x {points[:, 0].min():6.1f} to {points[:, 0].max():5.1f}, pushes with {force * STIFF[0] * WIRES:.2f} to {force * STIFF[1] * WIRES:.1f} N")


if __name__ == "__main__":
    main()
