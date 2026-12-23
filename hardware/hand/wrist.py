"""The joint between palm and wrist axle: what it carries in the scored runs, and what it can carry. Simulated loads, calculated strength.

  python -m simq submit --batch NAME --track pkg5 --entry hardware.hand.wrist:loads --jobs hardware/hand/jobs/wrist_30.jsonl
  python -m hardware.hand.wrist table NAME        the largest loads of that batch, and the stress they cause
  python -m hardware.hand.wrist                   the strength, and the rough case of a fall
  python -m hardware.hand.wrist proposal          a joint for the next palm that comes loose at a cheap screw before anything bends

A job of ``loads`` takes the parameters of bodies.trial:one and returns the same scored runs. Beside them it reads, once per control
tick of 5 ms, the force between the wrist and everything that turns with the roll joint, and moves it to the seat of the axle. A blow
shorter than a tick can be higher than what is read here.

THE JOINT. The 12 mm axle of the wrist ends in a bore of the palm, 3.4 mm deep, and one M5 screw from the front pulls it against a floor of 3.5 mm of
PETG. A moment tips the axle on the edge of its own end. The model below is a calculation with these assumptions:
  - The end of the axle presses on the floor from behind, the countersunk head from the front. Neither can pull on it: where they lift off, the pressure is
    zero. The pressure grows with the depth by which each is pushed in, the same for both. The wall of the bore would help and is left out.
  - Upper end: axle, screw and head tip as one stiff piece. Lower end: the head stays flat and the screw keeps its tension. The truth lies between, so
    treat the upper one as what the joint can at best carry, and don't rely on it above the lower one.
  - The palm around the boss is a plate of 6 mm, and half of the moment goes into it as bending at the edge of the boss, half as shear.
  - Strength of printed PETG 48 MPa across and 64 MPa along the layers (params.BEND, data sheet, not measured), the same in compression. The palm is
    printed on its back, so the plate bends along the layers and the floor is pressed across them. No fatigue, no creep; the creep will
    loosen the screw, so it has to be tightened again after a day.
  - Dynamic loads of a run count as steady ones.
THE FALL. The arm goes limp and the hand comes down on the edge of a table. ``MOVING`` kg move with it, everything gives like one spring, no damping: the force
is speed * sqrt(stiffness * mass). It hits either the tip of a finger, which is soft, or the front corner of the frame, which is hard.
"""
import argparse
from functools import lru_cache
from math import hypot, pi, sqrt

import numpy as np

from . import params as P

TORQUE = 1.                 # N m on the M5 screw: a short key, two fingers
NUT_FACTOR = .2             # tension = torque / (factor * diameter), the usual estimate for dry steel, +-30 %
SCREW_HEAD = 2.7, 4.65       # inner and outer radius of the ring under the countersunk head, seen along the axle
MOVING = 1.                 # kg: the hand, .55, and part of the forearm. Assumed
FALL = 50.                  # mm the hand drops freely before it hits. Assumed
HITS = dict(tip=(P.TIP, 50.), frame=(P.FRONT, 500.))       # x of the blow, mm, and stiffness, N/mm: params.K_DRIVE for the finger, a guess for the frame
KEEP = ("pull", "side", "bend", "twist")


class Meter:
    """Largest load at the axle seat of either hand. pull: N along the axle, away from the wrist. side: N across it. bend and twist: N m."""

    def __init__(self, robot):
        import mujoco as mj
        self.mj, self.robot, self.bodies = mj, robot, [robot.m.body(t + "wrist").id for t in "ab"]
        self.seat = 1e-3 * np.array([P.PALM[1], 0., 0.])
        self.top = {k: 0. for k in KEEP}
        self.worst = dict(bend=0.)

    def __call__(self, phase):
        m, v = self.robot.m, self.robot.v
        self.mj.mj_rnePostConstraint(m, v)
        for tag, b in zip("ab", self.bodies):
            R = v.xmat[b].reshape(3, 3)
            force, seat = v.cfrc_int[b, 3:], v.xpos[b] + R @ self.seat
            moment = v.cfrc_int[b, :3] + np.cross(v.subtree_com[m.body_rootid[b]] - seat, force)
            f, t = -R.T @ force, R.T @ moment
            now = dict(pull=float(f[0]), side=float(hypot(f[1], f[2])), bend=float(hypot(t[1], t[2])), twist=float(abs(t[0])))
            self.top = {k: max(self.top[k], now[k]) for k in KEEP}
            if now["bend"] > self.worst["bend"]:
                self.worst = dict(now, hand=tag, t=round(float(v.time), 3), phase=phase)


def loads(p):
    """simq entry: bodies.trial:one with the load on the axle seats in every record's metrics."""
    from bodies import trial
    from rig import g7
    step, meters = g7.G7Robot.step, {}

    def tick(self, command):
        out = step(self, command)
        if self not in meters:
            meters[self] = Meter(self)
        meters[self](getattr(command, "phase", ""))
        return out

    g7.G7Robot.step = tick
    try:
        out = trial.one(p)
    finally:
        g7.G7Robot.step = step
    ran = sorted((r for r in out["runs"] if r["executed"]), key=lambda r: r["metrics"]["order"])
    if len(ran) != len(meters):
        raise ValueError(f"{len(ran)} runs moved, {len(meters)} robots were read")
    for r, meter in zip(ran, meters.values()):
        r["metrics"]["axle"] = dict({k: round(x, 3) for k, x in meter.top.items()},
                                    worst={k: round(x, 3) if isinstance(x, float) else x for k, x in meter.worst.items()})
    return out


def ring(inner, outer, n=24, m=72):
    """(lever, area) of the pieces of a flat ring."""
    r, angle = inner + (np.arange(n) + .5) * (outer - inner) / n, (np.arange(m) + .5) * 2. * pi / m
    r, angle = (v.ravel() for v in np.meshgrid(r, angle))
    return r * np.cos(angle), r * (outer - inner) / n * 2. * pi / m


@lru_cache(maxsize=None)
def pressure(bend, tension, tilts=True):
    """Largest pressure in MPa of the axle's end on the floor and of the screw head on it, for ``bend`` in N m. None if nothing balances the moment."""
    hole, radius = SCREW_HEAD[0], P.AXLE[0]
    (x, a), (y, b) = ring(hole, radius), ring(*SCREW_HEAD)
    in_floor, in_head = tension / a.sum(), tension / b.sum()        # at rest, and per unit of depth both grow alike
    down = tip = 0.
    for _ in range(500):
        p = np.maximum(0., in_floor + down + tip * x)
        q = np.maximum(0., in_head - down - tip * y) if tilts else np.full_like(y, in_head)
        miss = np.array([(p * a).sum() - (q * b).sum(), (p * a * x).sum() - (q * b * y).sum() - 1e3 * bend])
        if np.abs(miss).max() < 1e-3 * (1. + bend):
            return float(p.max()), float(q.max())
        i, j = p > 0., (q > 0.) & tilts
        k = np.array([[a[i].sum() + b[j].sum(), (a * x)[i].sum() + (b * y)[j].sum()],
                      [(a * x)[i].sum() + (b * y)[j].sum(), (a * x * x)[i].sum() + (b * y * y)[j].sum()]])
        if abs(np.linalg.det(k)) < 1e-6:
            return None
        step = np.linalg.solve(k, -miss)
        down, tip = down + .5 * step[0], tip + .5 * step[1]
    return None


def stress(bend, pull=0., side=0., torque=TORQUE, tilts=True):
    """MPa under the axle's end and under the screw head (across the layers), and in the plate around the boss (along them)."""
    _, boss, _, _ = P.AXLE
    plate = P.PALM[1] - P.PALM[0]
    both = pressure(round(bend, 4), 1e3 * torque / (NUT_FACTOR * 5.) + round(max(0., pull), 1), tilts) or (float("inf"),) * 2
    return dict(floor=both[0], head=both[1], plate=3e3 * bend / (pi * boss * plate**2) + side / (pi * boss * plate))


def allowed(share=1., tilts=True, torque=TORQUE):
    """N m of bending that bring one of the three to ``share`` of its strength, and which."""
    limits = dict(floor=share * P.BEND[0], head=share * P.BEND[0], plate=share * P.BEND[1])
    low, high = 0., 40.
    while high - low > 1e-3:
        mid = .5 * (low + high)
        low, high = (mid, high) if all(v <= limits[k] for k, v in stress(mid, torque=torque, tilts=tilts).items()) else (low, mid)
    s = stress(low, torque=torque, tilts=tilts)
    return low, max(s, key=lambda k: s[k] / limits[k])


def fall(hit, height=FALL, mass=MOVING):
    """(force N, bending N m) at the joint for a blow across the hand."""
    x, k = HITS[hit]
    force = sqrt(2. * 9.81 * 1e-3 * height) * sqrt(1e3 * k * mass)
    return force, 1e-3 * force * (x - P.PALM[1])


def survives(hit, share=1.):
    """Height in mm from which the calculation says that the joint just holds."""
    return (allowed(share)[0] / fall(hit, 1.)[1])**2


# --- proposal for the next palm. A calculation, not a part: nothing of it is drawn, bought or tried -------------------------------
DISC = 22., 6.35            # mm: radius and thickness of a round plate of aluminium 6061-T6 (sold as .250 inch) in place of the printed floor
METAL = 276., 2.70e-3       # MPa yield and g/mm3 of 6061-T6, for plate and axle
FUSES, CIRCLE = 3, 17.      # M4 nylon screws, 120 degrees apart, and the radius they stand on
FUSE = 214., 8.78 * 84.     # N that break one: a supplier's test (plasticnutsandbolts.com/mechtech.html, dry nylon 6/6) and stress area times the strength
                            # of PA 66 in Bossard's table of thermoplastics (77 to 84 MPa). They differ by a factor of 3.4: pull a few apart before use
HIGHEST = 2.9               # N m, largest bending in the simulated runs read so far, see ``table``
EXTRA = dict(price=(30., 45.), g=20.)   # estimate: dollars for the plates of two hands, cut to order with shipping, and screws; grams more per hand


def opens(newton):
    """(least, most) N m of bending at which nylon screws of this strength let the palm go, over all directions. The palm tips on the plate's rim."""
    out = []
    for turn in np.radians(np.arange(0., 360., 5.)):
        lever = DISC[0] + CIRCLE * np.cos(turn + 2. * pi / FUSES * np.arange(FUSES))
        out.append(1e-3 * newton * (lever**2).sum() / lever.max())
    return min(out), max(out)


def proposal():
    """N m of bending at which each piece of the proposed joint reaches its strength. fuse: from the weakest to the strongest case."""
    (r, thick), axle, plate = DISC, P.AXLE[0], P.PALM[1] - P.PALM[0]
    return dict(fuse=(opens(FUSE[0])[0], opens(FUSE[1])[1]), axle=1e-3 * METAL[0] * pi / 4. * axle**3, disc=1e-3 * METAL[0] * pi * axle * thick**2 / 3.,
                palm=1e-3 * P.BEND[1] * pi * r * plate**2 / 3., screw=1e-3 * .8 * 20.1 * 830. * axle)       # M6 10.9 with a countersunk head: 80 % of its proof load


def proposal_text():
    m = proposal()
    low, high = m["fuse"]
    tip, frame = (fall(k)[1] for k in ("tip", "frame"))
    return f"""PROPOSAL for the palm, a calculation and not a part.
A plate of aluminium 6061-T6, {2 * DISC[0]:.0f} mm across and {DISC[1]:g} mm thick, takes the place of the printed floor. One M6x16 countersunk 10.9 screw holds it on the end of the
axle, metal on metal. {FUSES} nylon M4x12 screws on a circle of {2 * CIRCLE:.0f} mm hold the printed palm on the plate, tapped into it. A cord keeps the hand on the arm.
In a hard blow the nylon breaks, for cents, and nothing else is bent:
  bending at the joint, N m    largest in the simulated runs {HIGHEST:.1f}, fall of {FALL:.0f} mm on the tip {tip:.0f}, on the frame {frame:.0f}
  nylon screws let go          {low:.0f} to {high:.0f}, by two sources for their strength that differ a lot. Pull a few apart before use
  axle, 12 mm 6061-T6          {m['axle']:.0f} bends it.   Plate {m['disc']:.0f}.   Printed palm around the plate {m['palm']:.0f}.   M6 screw {m['screw']:.0f}.
So a fall on the tip may hold or break the nylon, one on the frame breaks it, and the axle stays straight either way.
Mass about {EXTRA['g']:.0f} g more per hand (the plate has {pi * DISC[0]**2 * DISC[1] * METAL[1]:.0f} g). Price about {EXTRA['price'][0]:.0f} to {EXTRA['price'][1]:.0f} dollars for two hands, an estimate: plates cut to order with shipping,
a bag of nylon screws, two M6 screws. Spare nylon screws cost cents.
Steel instead of nylon screws would hold the fall on the tip, but a fall on the frame then bends the axle, which is inside the wrist.
Open: the thread in the axle must be M6; the ring of the palm in front of the plate must leave the plug of the jaw servo its room; nylon creeps, so
the screws are tightened again after a day; the stiffness of the frame in a fall is a guess, and the wrist behind the axle is not designed."""


def table(lines):
    """Largest loads per task and what they do to the joint."""
    rows, bad = {}, 0
    for line in lines:
        for r in line["record"]["runs"] if line["status"] == "done" else []:
            if r["executed"]:
                rows.setdefault(r["request"]["task"], []).append(r)
                bad += r["stepper"] != "c"
    runs = [r for x in rows.values() for r in x]
    print(f"{len(runs)} runs that moved, {sum(r['delivered_with_touch'] for r in runs)} of them delivered with touch; not on the compiled stepper: {bad}")
    print("task        runs  pull N  side N  bend N m  twist N m   floor, head, plate MPa   worst in")
    for task, x in sorted(rows.items(), key=lambda i: -max(r["metrics"]["axle"]["bend"] for r in i[1])):
        top = {k: max(r["metrics"]["axle"][k] for r in x) for k in KEEP}
        s, w = stress(top["bend"], top["pull"], top["side"]), max(x, key=lambda r: r["metrics"]["axle"]["bend"])
        print(f"{task:11} {len(x):4}  {top['pull']:6.1f}  {top['side']:6.1f}  {top['bend']:8.2f}  {top['twist']:9.2f}   {s['floor']:6.1f} {s['head']:6.1f} {s['plate']:6.1f}      "
              f"request {w['request']['index']}, {w['condition']['name']}, {w['metrics']['axle']['worst']['phase']}, {'delivered' if w['delivered_with_touch'] else w['cause']}")
    bends = sorted(r["metrics"]["axle"]["bend"] for r in runs)
    print(f"bend over all runs: median {bends[len(bends) // 2]:.2f}, largest {bends[-1]:.2f} N m; the joint is calculated for {allowed()[0]:.1f} N m at best, {allowed(tilts=False)[0]:.1f} at worst")


def main():
    ap = argparse.ArgumentParser(prog="hardware.hand.wrist", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", nargs="?", choices=("strength", "table", "proposal"), default="strength")
    ap.add_argument("batch", nargs="?")
    a = ap.parse_args()
    if a.what == "table":
        from simq import store
        return table(store.results(a.batch))
    if a.what == "proposal":
        return print(proposal_text())
    for tilts in (True, False):
        m, where = allowed(tilts=tilts)
        print(f"Screw at {TORQUE:g} N m, {'head tips with the axle' if tilts else 'head stays flat, tension stays'}: the {where} reaches the strength of the plastic at {m:.1f} N m of bending, "
              f"half of it at {allowed(.5, tilts)[0]:.1f} N m. Screw 30 % looser or tighter: {allowed(1., tilts, .7 * TORQUE)[0]:.1f}, {allowed(1., tilts, 1.3 * TORQUE)[0]:.1f}.")
    for hit in HITS:
        force, bend = fall(hit)
        print(f"Fall of {FALL:.0f} mm on the {hit}: {force:.0f} N, {bend:.0f} N m, {'breaks' if bend > allowed()[0] else 'holds'}. It just holds a fall of {survives(hit):.1f} mm at best.")


if __name__ == "__main__":
    main()
