"""What a scored run asks of the joint between palm and wrist axle. Simulated loads. What the joint can carry stands in joint.py.

  python -m simq submit --batch NAME --track pkg5 --entry hardware.hand.wrist:loads --jobs hardware/hand/jobs/wrist_30.jsonl
  python -m hardware.hand.wrist NAME        the largest loads of that batch, by task and run by run, and what they mean for the joint
  python -m hardware.hand.wrist             the loads that the joint was designed for: TOP

A job of ``loads`` takes the parameters of bodies.trial:one and returns the same scored runs. Beside them it reads, once per control
tick of 5 ms, the force between the wrist and everything that turns with the roll joint, and moves it to the seat of the axle. A blow
shorter than a tick can be higher than what is read here.

A run counts as gone wrong from its accident or from the moment its object falls, whichever is first. A load after that is what a crash asks of
the hand and no working load, but the joint has to survive it too.
"""
import argparse
from math import hypot

import numpy as np

from . import params as P

KEEP = ("pull", "side", "bend", "twist")
# The ten largest of the 56 runs of pkg5-wrist03: baseline controller with the exact room (known), 30 requests of dev150, none and firstbuild. All ten are firstbuild.
# With the metal plate, 36 g more per hand and the seat of today six of these requests gave the same 12 verdicts and at most 5.47 N m (pkg5-plate06).
# A rougher reading that every scored run keeps, wrist_Nm, is up to 1.8 times the bending. In the 260 runs of pkg5-dev75 that moved it reached 14.7, while the robot tipped over.
# bend: N m and side: N at the same moment, at: x of the seat where they were read, mm; t: s; wrong: s when the run had gone wrong, None if it never did.
TOP = tuple(dict(zip(("bend", "side", "at", "request", "rooms", "task", "phase", "t", "wrong", "outcome"), r)) for r in (
    (5.43, 34.4, 53.2, 10, "unfamiliar", "handoff", "Withdraw", 41.18, 32.12, "box fell 59 mm at the hand-over"),
    (5.35, 44.9, 53.2, 18, "familiar", "plate", "Release", 18.74, 7.28, "collision while reaching"),
    (5.10, 34.4, 53.2, 17, "familiar", "bowl", "Clear", 18.86, 11.66, "collision while carrying"),
    (4.06, 28.6, 53.2, 22, "familiar", "drawer", "Pull", 12.63, 13.71, "collision a second after this load"),
    (3.69, 14.7, 53.2, 13, "familiar", "rack", "Enter", 5.39, None, "delivered"),
    (3.40, 30.9, 53.2, 7, "unfamiliar", "drawer", "Pull", 11.89, None, "delivered"),
    (3.31, 19.3, 53.2, 25, "familiar", "handoff", "Withdraw", 29.40, 27.30, "collision while letting go"),
    (2.90, 18.8, 53.2, 3, "unfamiliar", "plate", "Grip", 15.79, 17.50, "collision two seconds after this load"),
    (2.85, 15.5, 53.2, 2, "unfamiliar", "bowl", "Place", 16.23, None, "delivered"),
    (2.15, 30.1, 53.2, 11, "unfamiliar", "bin", "Enter", 9.76, 9.76, "this load is the collision")))


class Meter:
    """Largest load at the axle seat of either hand. pull: N along the axle, away from the wrist. side: N across it. bend and twist: N m."""

    def __init__(self, robot):
        import mujoco as mj
        self.mj, self.robot, self.bodies = mj, robot, [robot.m.body(t + "wrist").id for t in "ab"]
        self.seat = 1e-3 * np.array([P.AXLE_SEAT, 0., 0.])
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
        r["metrics"]["axle"] = dict({k: round(x, 3) for k, x in meter.top.items()}, at=P.AXLE_SEAT,
                                    worst={k: round(x, 3) if isinstance(x, float) else x for k, x in meter.worst.items()})
    return out


def wrong(r):
    """Seconds until a run had gone wrong: its accident, or its object falls. None if neither happened."""
    seen = r["metrics"]["observed"]
    times = [t for t in (seen["accident_s"], (seen["drop"] or {}).get("t")) if t is not None]
    return min(times, default=None)


def when(bend_t, wrong_t):
    return "never went wrong" if wrong_t is None else f"{'BEFORE it went wrong' if bend_t < wrong_t else 'after it went wrong'}, {wrong_t:.1f} s"


def table(lines):
    """Largest loads per task, then the ten largest runs."""
    from . import joint
    rows, bad = {}, 0
    for line in lines:
        for r in line["record"]["runs"] if line["status"] == "done" else []:
            if r["executed"]:
                rows.setdefault(r["request"]["task"], []).append(r)
                bad += r["stepper"] != "c"
    runs = [r for x in rows.values() for r in x]
    bend = lambda r: r["metrics"]["axle"]["bend"]
    print(f"{len(runs)} runs that moved, {sum(r['delivered_with_touch'] for r in runs)} of them delivered with touch; not on the compiled stepper: {bad}")
    print("task        runs  pull N  side N  bend N m  twist N m")
    for task, x in sorted(rows.items(), key=lambda i: -max(map(bend, i[1]))):
        top = {k: max(r["metrics"]["axle"][k] for r in x) for k in KEEP}
        print(f"{task:11} {len(x):4}  {top['pull']:6.1f}  {top['side']:6.1f}  {top['bend']:8.2f}  {top['twist']:9.2f}")
    print("\nN m   at s   request")
    for r in sorted(runs, key=bend, reverse=True)[:10]:
        w, q = r["metrics"]["axle"]["worst"], r["request"]
        print(f"{w['bend']:5.2f} {w['t']:6.1f}   {q['index']} {q['task']}, {'familiar' if q['familiar'] else 'unfamiliar'}, {r['condition']['name']}, {w['phase']}, "
              f"{'delivered' if r['delivered_with_touch'] else r['cause']}; {when(w['t'], wrong(r))}")
    bends, clean = sorted(map(bend, runs)), [bend(r) for r in runs if wrong(r) is None or r["metrics"]["axle"]["worst"]["t"] < wrong(r)]
    print(f"\nBend over all runs: median {bends[len(bends) // 2]:.2f}, largest {bends[-1]:.2f}, largest before a run went wrong {max(clean):.2f}, "
          f"in a delivered run {max((bend(r) for r in runs if r['delivered_with_touch']), default=0.):.2f} N m. The joint holds {min(joint.allowed().values()):.0f} in the worst case.")


def main():
    ap = argparse.ArgumentParser(prog="hardware.hand.wrist", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("batch", nargs="?")
    a = ap.parse_args()
    if a.batch:
        from simq import store
        return table(store.results(a.batch))
    for r in TOP:
        print(f"{r['bend']:.2f} N m, {r['side']:.0f} N   {r['request']} {r['task']}, {r['rooms']}, {r['phase']} at {r['t']:.1f} s; {when(r['t'], r['wrong'])}: {r['outcome']}")


if __name__ == "__main__":
    main()
