"""What a scored run asks of the joint between palm and wrist axle. Simulated loads. What the joint can carry stands in joint.py.

  python -m simq submit --batch NAME --track pkg5 --entry hardware.hand.wrist:loads --jobs hardware/hand/jobs/wrist_30.jsonl
  python -m hardware.hand.wrist NAME        the largest loads of that batch, by task and run by run, and what they mean for the joint
  python -m hardware.hand.wrist             the largest loads that were metered so far: TOP

A job of ``loads`` takes the parameters of bodies.trial:one and returns the same scored runs. Beside them it reads, once per control
tick of 5 ms, the force between the wrist and everything that turns with the roll joint, and moves it to the seat of the axle. A blow
shorter than a tick can be higher than what is read here.

It also keeps how far each hand pitched up, by how far its palm had rolled (metrics.axle.up): the drawn wrist goes less far than the simulated joint, manifest.json, swing.

A run counts as gone wrong from its accident or from the moment its object falls, whichever is first. A load after that is what a crash asks of
the hand and no working load, but the joint has to survive it too.
"""
import argparse
from math import hypot

import numpy as np

from . import params as P

KEEP = ("pull", "side", "bend", "twist")
RUNS = 149
# The largest load of every request that asked for 3.4 N m or more, out of all runs that this meter has read, RUNS of them: requests of dev150, baseline controllers, the hands
# cad_pair on outboard155_flat, simulated. THAT IS NO LIMIT. The requests were picked, as the first of the set or by the rougher reading below, and nobody searched for the worst.
#   pkg5-wrist03   56 runs, the first 30 requests, known, none and firstbuild, the older palm
#   pkg5-plate06   12 runs, six of these requests again with the metal plate, 36 g more per hand and the seat of today: the same 12 verdicts
#   chk5w-loads01  10 runs, 8 with known and 2 with camera, and chk5w-loads02, 31 runs, 5 and 26: a separate checker, requests with a high reading of the rougher kind
#   pkg5-loads03   40 runs, 5 with known and 35 with camera, all five conditions of 8 requests: the highest in the rougher reading that had not been read. Not read, because the
#                  planner finds no way for them on this body: camera 55, 57 and 63, known 28
# In 106 of these runs the robot never tips over, and the largest load is that of request 115. In the other 43 ten loads are above 15.8 N m, what the palm holds in the worst
# case. Four of the ten came with the blow itself, six 7 to 14 s after the robot began to tip, because the arm presses on.
# The rougher reading is wrist_Nm, that every scored run keeps: the whole torque at the wrist, twist too, at every step and not once per tick. Over the 149 runs it was between
# .77 and 9.2 times the bending, and more than 1.8 times in 44 of them. So it shows which runs to read next, but it is neither a measure of the bending nor a limit.
# The openings beside the plate have changed since wrist03, plate06 and loads01, with 12 g more per palm: request 144, tried once more with it, had the same collision
# at the same moment and 10.26 N m.
# Read since, and left out of TOP because the printed page quotes it: p3i-score, the candidate controllers of round 4 (plant/candidate.py) on the first 60 requests of dev150, none and
# firstbuild, 232 runs that moved. None asked for more than 10.54 N m (camera 58, rack: a collision, and the robot tips over), 5.23 where the robot never tips over, 4.11 before a run
# had gone wrong and 3.53 in the 204 delivered runs. Measured before the hand had its opening law (mjcf.Opening).
# bend: N m and side: N at the same moment, at: x of the seat where they were read, mm; errors: the condition; t: s; wrong: s when the run had gone wrong, None if
# it never did; tips: s when the whole robot began to tip over, None if it never did in that run: the middle of the ground pressure came within 30 mm of the edge between the wheels.
TOP = tuple(dict(zip(("bend", "side", "at", "request", "controller", "errors", "rooms", "task", "phase", "t", "wrong", "tips", "outcome"), r)) for r in (
    (32.79, 202.1, 50.8, 88, "camera", "mid", "unfamiliar", "rack", "Grip", 14.01, 4.80, 4.86, "collision with something the camera missed, and the robot tips over. The arm presses on"),
    (16.98, 274.9, 50.8, 14, "camera", "firstbuild", "unfamiliar", "palmbrush", "Reach", 5.66, 5.66, 5.72, "collision with something the camera missed, and the robot tips over"),
    (16.60, 39.4, 50.8, 58, "camera", "tuned", "unfamiliar", "rack", "Withdraw", 19.19, 5.03, 5.38, "collision with something the camera missed, and the robot tips over. The arm presses on"),
    (15.86, 131.5, 50.8, 76, "camera", "firstbuild", "unfamiliar", "mug", "Reach", 4.42, 4.41, 4.47, "collision with something the camera missed, and the robot tips over"),
    (11.57, 41.1, 50.8, 121, "known", "firstbuild", "familiar", "mug", "Enter", 6.77, 6.95, 6.62, "the robot tips over, collision while reaching"),
    (10.37, 84.7, 50.8, 144, "known", "firstbuild", "unfamiliar", "shelf", "Advance", 17.98, 17.35, 17.58, "collision while reaching, and the robot tips over"),
    (8.61, 53.1, 50.8, 115, "camera", "firstbuild", "unfamiliar", "handoff", "Withdraw", 29.46, 20.61, None, "box fell 32 mm at the hand-over, then a collision"),
    (6.62, 38.9, 50.8, 100, "known", "firstbuild", "familiar", "handoff", "Withdraw", 29.37, 27.09, None, "collision while carrying"),
    (6.02, 36.6, 50.8, 55, "known", "firstbuild", "unfamiliar", "handoff", "Withdraw", 30.30, 28.00, None, "collision while carrying"),
    (5.48, 50.3, 50.8, 40, "camera", "firstbuild", "familiar", "handoff", "Withdraw", 31.55, 29.27, None, "collision while carrying"),
    (5.47, 44.6, 50.8, 18, "known", "firstbuild", "familiar", "plate", "Place", 16.40, 7.28, None, "collision while reaching"),
    (5.43, 34.4, 53.2, 10, "known", "firstbuild", "unfamiliar", "handoff", "Withdraw", 41.18, 32.12, None, "box fell 59 mm at the hand-over"),
    (5.41, 40.4, 50.8, 48, "known", "mid", "unfamiliar", "plate", "Release", 25.25, 10.22, None, "collision while reaching"),
    (5.28, 68.8, 50.8, 119, "camera", "firstbuild-high", "unfamiliar", "palmbrush", "Reach", 5.93, 4.45, 4.51, "collision with something the camera missed, and the robot tips over"),
    (5.19, 34.4, 50.8, 17, "known", "firstbuild", "familiar", "bowl", "Clear", 18.86, 11.66, None, "collision while carrying"),
    (4.83, 27.1, 50.8, 56, "camera", "firstbuild-high", "unfamiliar", "bin", "Lower", 18.20, 7.90, 8.16, "collision with something the camera missed, and the robot tips over"),
    (4.49, 34.2, 50.8, 47, "known", "firstbuild", "unfamiliar", "bowl", "Release", 19.50, 12.45, 19.43, "collision while gripping, and the robot tips over"),
    (4.09, 31.1, 50.8, 107, "known", "firstbuild", "unfamiliar", "bowl", "Release", 18.29, 11.17, None, "collision while carrying"),
    (4.06, 28.6, 53.2, 22, "known", "firstbuild", "familiar", "drawer", "Pull", 12.63, 13.71, None, "collision a second after this load"),
    (3.83, 15.2, 50.8, 13, "known", "firstbuild", "familiar", "rack", "Enter", 5.39, None, None, "delivered"),
    (3.40, 30.9, 53.2, 7, "known", "firstbuild", "unfamiliar", "drawer", "Pull", 11.89, None, None, "delivered")))


class Meter:
    """Largest load at the axle seat of either hand. pull: N along the axle, away from the wrist. side: N across it. bend and twist: N m."""

    def __init__(self, robot):
        import mujoco as mj
        self.mj, self.robot, self.bodies = mj, robot, [robot.m.body(t + "wrist").id for t in "ab"]
        self.seat = 1e-3 * np.array([P.AXLE_SEAT, 0., 0.])
        self.turns = [[int(robot.m.joint(t + k).qposadr[0]) for k in ("pitch", "roll")] for t in "ab"]
        self.top = {k: 0. for k in KEEP}
        self.up = {k: 0. for k in (0, 45, 90, 135)}
        self.worst = dict(bend=0.)

    def __call__(self, phase):
        m, v = self.robot.m, self.robot.v
        self.mj.mj_rnePostConstraint(m, v)
        for pitch, roll in self.turns:                              # radians, level at zero, a hand that points up is negative
            near = 45 * round(abs(np.degrees(v.qpos[roll])) / 45.) % 180
            self.up[near] = max(self.up[near], -float(np.degrees(v.qpos[pitch])))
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
        r["metrics"]["axle"] = dict({k: round(x, 3) for k, x in meter.top.items()}, at=P.AXLE_SEAT, up={str(k): round(x, 1) for k, x in meter.up.items()},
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
    stands = [bend(r) for r in runs if r["event_s"].get("tip") is None]
    print(f"\nBend over all runs: median {bends[len(bends) // 2]:.2f}, largest {bends[-1]:.2f}, in the {len(stands)} runs in which the robot never tips over "
          f"{max(stands, default=0.):.2f}, before a run went wrong {max(clean, default=0.):.2f}, "
          f"in a delivered run {max((bend(r) for r in runs if r['delivered_with_touch']), default=0.):.2f} N m. The joint holds {min(joint.allowed().values()):.0f} in the worst case.")


def main():
    ap = argparse.ArgumentParser(prog="hardware.hand.wrist", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("batch", nargs="?")
    a = ap.parse_args()
    if a.batch:
        from simq import store
        return table(store.results(a.batch))
    for r in TOP:
        print(f"{r['bend']:.2f} N m, {r['side']:.0f} N   {r['request']} {r['task']}, {r['rooms']}, {r['controller']}, {r['errors']}, {r['phase']} at {r['t']:.1f} s; "
              f"{when(r['t'], r['wrong'])}: {r['outcome']}")


if __name__ == "__main__":
    main()
