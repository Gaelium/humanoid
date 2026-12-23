"""The joint between palm and wrist axle: what it carries in the scored runs, and what it can carry. Simulated loads, calculated strength.

  python -m simq submit --batch NAME --track pkg5 --entry hardware.hand.wrist:loads --jobs hardware/hand/jobs/wrist_30.jsonl
  python -m hardware.hand.wrist table NAME        the largest loads of that batch, and the stress they cause
  python -m hardware.hand.wrist                   the strength, and the rough case of a fall

A job of ``loads`` takes the parameters of bodies.trial:one and returns the same scored runs. Beside them it reads, once per control
tick of 5 ms, the force between the wrist and everything that turns with the roll joint, and moves it to the seat of the axle. A blow
shorter than a tick can be higher than what is read here.

THE JOINT. The 12 mm axle of the wrist ends in a bore of the palm, 3.4 mm deep, and one M5 screw from the front pulls it against a floor of 3.5 mm of
PETG. A moment tips the axle on the edge of its own end. The model below is a hand calculation with these assumptions:
  - The floor alone carries, as a ring under the end of the axle: screw tension spread evenly, the moment as in a beam section. The wall of the bore would help.
  - The palm around the boss is a plate of 6 mm, and half of the moment goes into it as bending at the edge of the boss, half as shear.
  - Strength of printed PETG 48 MPa across and 64 MPa along the layers (params.BEND, data sheet, not measured), the same in compression. The palm is
    printed on its back, so the plate bends along the layers and the floor is pressed across them. No fatigue, no creep; the creep will
    loosen the screw, so it has to be tightened again after a day.
  - Dynamic loads of a run count as steady ones.
THE FALL. The arm goes limp and the hand comes down on the edge of a table. ``MOVING`` kg move with it, everything gives like one spring, no damping: the force
is speed * sqrt(stiffness * mass). It hits either the tip of a finger, which is soft, or the front corner of the frame, which is hard.
"""
import argparse
from math import hypot, pi, sqrt

import numpy as np

from . import params as P

TORQUE = 1.                 # N m on the M5 screw: a short key, two fingers
NUT_FACTOR = .2             # tension = torque / (factor * diameter), the usual estimate for dry steel, +-30 %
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


def stress(bend, pull=0., side=0., torque=TORQUE):
    """MPa in the floor under the axle's end (across the layers) and in the plate around the boss (along them)."""
    r, boss, _, _ = P.AXLE
    hole = 2.7
    area, section = pi * (r**2 - hole**2), pi / 4. * (r**4 - hole**4) / r
    tension = 1e3 * torque / (NUT_FACTOR * 5.) + max(0., pull)
    plate = P.PALM[1] - P.PALM[0]
    return dict(floor=tension / area + 1e3 * bend / section, plate=3e3 * bend / (pi * boss * plate**2) + side / (pi * boss * plate))


def allowed(share=1.):
    """N m of bending that bring one of the two to ``share`` of its strength, and which."""
    zero, one = stress(0.), stress(1.)
    return min(((share * s - zero[k]) / (one[k] - zero[k]), k) for k, s in zip(("floor", "plate"), P.BEND))


def fall(hit, height=FALL, mass=MOVING):
    """(force N, bending N m) at the joint for a blow across the hand."""
    x, k = HITS[hit]
    force = sqrt(2. * 9.81 * 1e-3 * height) * sqrt(1e3 * k * mass)
    return force, 1e-3 * force * (x - P.PALM[1])


def survives(hit, share=1.):
    """Height in mm from which the calculation says that the joint just holds."""
    return (allowed(share)[0] / fall(hit, 1.)[1])**2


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
    print("task        runs  pull N  side N  bend N m  twist N m   floor MPa  plate MPa   worst in")
    for task, x in sorted(rows.items(), key=lambda i: -max(r["metrics"]["axle"]["bend"] for r in i[1])):
        top = {k: max(r["metrics"]["axle"][k] for r in x) for k in KEEP}
        s, w = stress(top["bend"], top["pull"], top["side"]), max(x, key=lambda r: r["metrics"]["axle"]["bend"])
        print(f"{task:11} {len(x):4}  {top['pull']:6.1f}  {top['side']:6.1f}  {top['bend']:8.2f}  {top['twist']:9.2f}   {s['floor']:9.1f}  {s['plate']:9.1f}   "
              f"request {w['request']['index']}, {w['condition']['name']}, {w['metrics']['axle']['worst']['phase']}, {'delivered' if w['delivered_with_touch'] else w['cause']}")
    bends = sorted(r["metrics"]["axle"]["bend"] for r in runs)
    print(f"bend over all runs: median {bends[len(bends) // 2]:.2f}, largest {bends[-1]:.2f} N m; the joint is calculated for {allowed()[0]:.1f} N m")


def main():
    ap = argparse.ArgumentParser(prog="hardware.hand.wrist", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", nargs="?", choices=("strength", "table"), default="strength")
    ap.add_argument("batch", nargs="?")
    a = ap.parse_args()
    if a.what == "table":
        from simq import store
        return table(store.results(a.batch))
    m, where = allowed()
    print(f"Screw at {TORQUE:g} N m. The {where} reaches the strength of the plastic at {m:.1f} N m of bending, half of it at {allowed(.5)[0]:.1f} N m.")
    for hit in HITS:
        force, bend = fall(hit)
        s = stress(bend)
        print(f"Fall of {FALL:.0f} mm on the {hit}: {force:.0f} N, {bend:.0f} N m, {s['floor']:.0f} MPa in the floor and {s['plate']:.0f} in the plate, "
              f"{'breaks' if s['floor'] > P.BEND[0] or s['plate'] > P.BEND[1] else 'holds'}. It just holds a fall of {survives(hit):.1f} mm.")


if __name__ == "__main__":
    main()
