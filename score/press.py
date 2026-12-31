"""How hard a hand presses the article on whatever supports it, at every physics step (0.25 ms). A record and a column. The headline asks only for that of
brush and scrubber, which may not go above verdict.TOOL_N in any phase (verdict.bore), and the other verdicts for none. score/verdict.py (``gentle``) says what would remain of the headline if a press above PRESS_N failed it.

    press = (normal forces of everything that touches the article and is not the robot) - (what they carry of its weight), in every
            step in which a hand presses on the article as well

What belongs to it. Every contact of the article with something that is no robot: worktop, draining board, basin, but also the lip of a sink, a wire
or a tine of a rack, the side of a shelf, a canister and any other object. A bowl on a rack touches several tines and a block in the corner
of a sink a floor and a wall: their forces are added up as numbers, so two walls that push against each other don't cancel out. Of the weight only
what the contacts carry upwards is taken off, so a wall that is pushed sideways counts in full. Both hands count together, and so does a finger that
comes down on an article it doesn't hold. The squeeze of a hand is no press, for it is no contact with a support. Drawer and cupboard are fixed to their
frame and have no press at all.
A step in which the article and its support overlap by more than verdict.DEEP_MM, while they did not in the step before, is left out, and ``deep_ms`` adds up how long that was. Two boxes that lie flat on
each other are now and then found tens of mm deep in each other for one step of 0.25 ms (fable/skills_bimanual.py), and the solver then answers with thousands of N: camera palmbrush 104 had 4 such points
62.7 mm deep and 7,011 N between a step with 8 N and one with 6 N. A real overlap grows, so it is seen on its way there, and one that lasts counts from its second step on. Hits and touches (score/grazes.py, score/observe.py) do not leave such steps out: in none of the 2,398
runs of base03 and p3d-steps in which a robot moved did this fault meet a part of the robot.
As with touches and hits a peak counts however short it is, so an article that rocks or lands while a finger is still on it can go over the limit without
being pushed that hard. ``push_N`` tells the two apart: the most that was surely the doing of the hands, that is of the press of each step no more than the
force with which they act on the article then. The table says in how many runs only the bump went over. An article that no hand touches any more, one that is
dropped for example, has no press: score/observe.py measures drops.

A run keeps metrics.press: weight and limit, for the whole run the highest press with its time, phase, support (``thing``), the force of the hands then, push_N, and
the time above the limit, and the same in ``parts``
    grasp   until the article has been LIFTED once (after a second attempt began: once more)
    way     carried: a carried article that meets something
    place   everything after that: lowering, setting down, letting go. The phases that belong to it alone (DOWN) count here even if the article never came up
    work    the phases Press and Wipe of scrubber and palmbrush, in which the task itself asks for pressing (robot/home.py has a gate of its own for it).
            Not in the figures for the whole run; the table names its peak apart. In any other task these names change nothing
and metrics.closing_mm, how far the article went sideways while the jaws closed. How far it had been moved before (prior_mm), how far it slid in the hand
between grip and release (drift_mm) and its heading in the end (heading_deg) have always been in the records; ``heading`` says what the last is worth.

THE SCALES, a second figure beside the press, metrics.press.scale. In every record since 30 December 2026; a job with "scale": false (score/run.py) goes without and is the same in every other field. No verdict, column or limit asks for it, and PRESS_N was
not made for it.
    scale = highest mean over MEAN_MS of  (what scales under each support would show, added up) - (what the supports carry of the weight), over the same steps as the press
Every support piece (one shape: the worktop, a lip, a tine) stands on scales of its own that feel all directions: the normal forces of one piece are added as vectors, and the lengths of these sums are added up as numbers.
So a push against a wall, the two sides of a corner and two walls that push against each other count as in the press. It differs from the press in two things.
(1) A piece can't pull. In MuJoCo 3.3.7 the normal between a round foot and a flat box is now and then turned round for a step (study14/trace.py; "reversed EPA normals", repaired in MuJoCo 4.2.0). The
solver then pulls the dish down at one point and holds it up with as much more at the others. The press counts both, 10 N down and 14 N up as 24, and scales show the 4 N that are left.
(2) It is a mean over 10 ms. A contact in this simulation is a spring and damper with a time of 5 ms, and how high the force of a bump rises within that time is a number of that setting and not of the dish:
half the time doubles it, whatever the length of a step. The mean over 10 ms, which is what the bump takes of the movement, then moves by about a third at most (study14/landing.py). A steady push reads the same in both.
What it can't tell: what a bump does to a real dish, whose force is higher and over within 1 ms; it only says how much movement was stopped. A piece that is clasped from two sides, a tine in the handle of a mug for example, shows only
the difference. A step that the press leaves out is left out here too, and between two parts of a run the mean begins anew.

For the compiled stepper rig/contacts.c adds the forces up behind score.grazes.Grazes, whose look it shares; ``watch`` is the same in numpy.
A record that lacks metrics.press was made before 24 December 2026 or missed a step. It is "not recorded", never zero.

    python -m score.press BATCH [BATCH ...]     the hardest presses of a batch, one line per run, and what their
                                                switches ASSUMED (score/table.py). For a batch from before, what the old audit of bowl,
                                                plate and spoon saw at every 5 ms, without phase
    score/jobs/base04.jsonl, steps04.jsonl      the requests of base03 and p3d-steps again, at none and firstbuild: 300 jobs each, for score.run:one. Then
                                                score.table compare BASE STEPS --by gentle shows both sides by the press.
"""
import argparse
import ctypes as ct
from math import hypot, sqrt

import mujoco as mj
import numpy as np

from . import verdict

MEAN_MS, MOST = 10., 40  # ms over which the scales take their mean; steps that rig/contacts.c has room for (MEAN)
LIFTED = .010           # m that the article must have risen above its first place to count as picked up
WORK, WIPED = ("Press", "Wipe"), verdict.WIPED      # phases, and the only tasks in which they are work
DOWN = ("Place", "Land", "Release", "Clear", "Withdraw", "Settle")
WAY = ("Lift", "Transfer", "Show", "Present", "Ready", "Receive", "Share", "Yield", "Separate")
PARTS = ("grasp", "way", "place")
# Goals with a heading, and after how many degrees the article looks the same again: a block that is turned by half a turn stands as before. Only cup, mug,
# bowl and plate have a gate for it. In the rest of the tasks the goal says nothing: the round and hidden ones, furniture, and the handoff, which turns the box
# by about 100 degrees between the hands in every run, also without errors.
TURN = dict(cup=360., mug=360., bowl=360., plate=360., spoon=360., bin=180., block=180., scrubber=180.)
OFF_DEG, SLID_MM, MOVED_MM = 10., 8., 8.        # the gates of robot/home.py: heading of a dish, drift in the hand, moved before the grip
NOTHING = dict(deep_ms=0., peak_N=0., push_N=0., over_ms=0., parts={})     # a run without a single step


def heading(task, degrees):
    """Final heading error of the article in degrees, or None where the goal has no heading. ``degrees``: metrics.heading_deg, 0 to 180."""
    turn = TURN.get(task)
    return None if turn is None or degrees is None else min(degrees % turn, turn - degrees % turn)


class Hold(ct.Structure):
    _fields_ = [("kind", ct.c_void_p)] + [(n, ct.c_double) for n in ("weight", "limit", "deep", "peak", "hand", "push")] + [(n, ct.c_longlong) for n in ("at", "over", "held", "faulty")] \
        + [(n, ct.c_int) for n in ("thing", "sunk", "span", "slot")] + [("when", ct.c_longlong), ("mean", ct.c_double), ("last", ct.c_double * MOST)]


class Press:
    """Belongs to one Grazes, which calls it."""

    def __init__(self, scale=False):
        self.robot, self.parts, self.phase, self.closing, self.began = None, {}, "", None, None
        self.scale, self.scales, self.was = scale, {}, None

    def start(self, robot, eye=None):
        self.robot, m, task = robot, robot.m, robot.task
        self.kind = np.zeros(m.ngeom, np.uint8)
        self.kind[list(robot.mon.robot)] = 2
        self.kind[list(task.object)] = 1
        self.wrench, self.on = np.zeros(6), not task.furniture
        self.hold = Hold(kind=self.kind.ctypes.data, weight=-m.opt.gravity[2] * m.body_subtreemass[task.item.id], limit=verdict.PRESS_N, deep=1e-3 * verdict.DEEP_MM, peak=-1., span=round(1e-3 * MEAN_MS / robot.dt) if self.scale else 0)
        if self.hold.span > MOST:
            raise ValueError(f"The scales take their mean over {MOST} steps at most, not {self.hold.span}")
        if self.on and eye is not None:
            eye.hold = ct.addressof(self.hold)      # Grazes keeps this object, and lets the eye go before it

    def tick(self, phase):
        """Before the step of a new tick is looked at: what the steps until now saw belongs to the phase of then."""
        self.take()
        if self.on:
            x, y = self.robot.task.item.xpos[:2].tolist()
            if phase == "Grip":
                if self.phase != phase:
                    self.began = x, y
                self.closing = 1e3 * hypot(x - self.began[0], y - self.began[1])
        self.phase = phase
        if self.scale and self.on and self.part() != self.was:      # what was wiped or lifted is not the business of what comes next
            self.was = self.part()
            self.hold.last[:] = [0.] * MOST

    def part(self):
        return "work" if self.phase in WORK and self.robot.task.k in WIPED else "place" if self.phase in DOWN else "grasp" if self.robot.task.lift < LIFTED else "way" if self.phase in WAY else "place"

    def take(self):
        h = self.hold
        if h.mean > self.scales.get(self.part(), (0.,))[0]:
            self.scales[self.part()] = h.mean, h.when, self.phase
        h.mean = 0.
        if not h.held:
            return
        z = self.parts.setdefault(self.part(), dict(peak_N=0., push_N=0., steps=0, over=0))
        z["steps"], z["over"], z["push_N"] = z["steps"] + h.held, z["over"] + h.over, max(z["push_N"], h.push)
        if h.peak > z["peak_N"]:
            z.update(peak_N=h.peak, at=h.at, phase=self.phase, thing=h.thing, hands_N=h.hand)
        h.peak, h.push, h.held, h.over = -1., 0., 0, 0

    def weigh(self, step, load):
        h, total = self.hold, 0.
        if not h.span:
            return
        h.last[h.slot] = load
        h.slot = (h.slot + 1) % h.span
        for x in h.last[:h.span]:
            total += x
        if total / h.span > h.mean:
            h.mean, h.when = total / h.span, step

    def watch(self, step):
        """``press`` of rig/contacts.c in Python, for the step that has just been made: the same sums in the same order."""
        v, kind, h = self.robot.v, self.kind, self.hold
        if not self.on:
            return
        pairs = v.contact.geom
        kinds = kind[pairs]
        mine = np.flatnonzero((kinds[:, 0] == 1) != (kinds[:, 1] == 1)) if len(pairs) else ()
        was, h.sunk = h.sunk, any(v.contact.dist[j] < -h.deep for j in mine if kinds[j].sum() != 3)
        if not len(mine) or len({int(kinds[j].sum()) == 3 for j in mine}) < 2:
            return self.weigh(step, 0.)
        if h.sunk and not was:
            h.faulty += 1
            return
        total, up, push, on, load, pan = 0., 0., [0., 0., 0.], {}, 0., {}
        for j in mine:
            mj.mj_contactForce(self.robot.m, v, j, self.wrench)
            w, frame = self.wrench.tolist(), v.contact.frame[j].tolist()
            if not w[0] > 0.:
                continue
            first = kinds[j, 1] == 1
            sign = 1. if first else -1.
            if kinds[j].sum() == 3:
                for i in range(3):
                    push[i] += sign * (frame[i] * w[0] + frame[3 + i] * w[1] + frame[6 + i] * w[2])
                continue
            other = int(pairs[j, 0] if first else pairs[j, 1])
            total += w[0]
            up += sign * frame[2] * w[0]
            on[other] = on.get(other, 0.) + w[0]
            pan[other] = [x + sign * n * w[0] for x, n in zip(pan.get(other, (0., 0., 0.)), frame)]
        hand = sqrt(push[0] * push[0] + push[1] * push[1] + push[2] * push[2])
        if not hand > 0. or not on:
            return self.weigh(step, 0.)
        borne = min(max(up, 0.), h.weight)
        f = total - borne
        for x, y, z in pan.values():
            load += sqrt(x * x + y * y + z * z)
        self.weigh(step, load - borne)
        h.push = max(h.push, min(f, hand))
        h.held += 1
        h.over += f > h.limit
        if f > h.peak:
            h.peak, h.hand, h.at, h.thing = f, hand, step, max(on, key=on.get)

    def found(self, unread=0):
        """For metrics. ``unread``: steps that nobody looked at."""
        if self.robot is None or unread:
            return dict(press=None)
        self.take()
        if not self.on:
            return dict(press=dict(furniture=True))
        dt, name = self.robot.dt, lambda i: self.robot.m.geom(i).name

        def told(z):
            return dict(peak_N=round(max(0., z["peak_N"]), 2), over_ms=round(1e3 * dt * z["over"], 2), touching_ms=round(1e3 * dt * z["steps"], 2), push_N=round(z["push_N"], 2),
                        **(dict(t=round(z["at"] * dt, 5), phase=z["phase"], thing=name(z["thing"]), hands_N=round(z["hands_N"], 2)) if "at" in z else {}))
        parts = {k: told(z) for k, z in self.parts.items()}
        return dict(press=dict(limit_N=self.hold.limit, weight_N=round(self.hold.weight, 3), deep_ms=round(1e3 * dt * self.hold.faulty, 2), **whole(parts), parts=parts, **(dict(scale=self.scaled(dt)) if self.scale else {})), closing_mm=self.closing)

    def scaled(self, dt):
        """What the scales showed: the highest mean of the run, without ``work`` as in ``whole``, with the time at which it ended, and that of each part."""
        mine = [(*self.scales[k], k) for k in PARTS if k in self.scales]
        n, at, phase, part = max(mine, key=lambda x: x[0], default=(0., None, None, None))
        return dict(mean_ms=MEAN_MS, N=round(n, 2), t=at and round(at * dt, 5), phase=phase, part=part, parts={k: round(x[0], 2) for k, x in self.scales.items()})


def whole(parts):
    """The figures of a run from those of its parts, without ``work``."""
    mine = {k: parts[k] for k in PARTS if k in parts}
    if not mine:
        return dict(peak_N=0., push_N=0., over_ms=0.)
    k = max(mine, key=lambda k: mine[k]["peak_N"])
    return dict({n: v for n, v in mine[k].items() if n != "touching_ms"}, push_N=max(z["push_N"] for z in mine.values()), over_ms=round(sum(z["over_ms"] for z in mine.values()), 2), part=k)


def main():
    from . import table
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("batches", nargs="+")
    ap.add_argument("--condition", help="only this one")
    ap.add_argument("--over", type=float, default=verdict.PRESS_N, help="only runs with a press above so many N")
    ap.add_argument("--delivered", action="store_true", help="only runs that the headline counts as delivered")
    a = ap.parse_args()
    try:
        runs, _ = table.load(a.batches, table.ODD)
    except ValueError as error:
        raise SystemExit(str(error))
    runs = [r for r in runs if r["executed"] and a.condition in (None, r["condition"]["name"]) and (r["delivered_with_touch"] or not a.delivered)]
    known = [r for r in runs if verdict.knows_press(r)]
    old = [(r["metrics"]["peak_N"], r) for r in runs if not verdict.knows_press(r) and r["metrics"].get("peak_N") is not None]
    print("\n".join([f"{len(runs)} simulated runs, press recorded in {len(known)}", *(f"ASSUMED: {x}" for x in table.assumed(runs))]))
    words = lambda r: f"  {table.who(r)}, {r['condition']['name']}, {r['request']['task']} {r['request']['index']}{'' if r['delivered_with_touch'] else ' (not delivered)'}: "
    for r in sorted(known, key=verdict.press_N, reverse=True):
        if verdict.press_N(r) > a.over:
            print(words(r) + "; ".join(f"{k} {z['peak_N']:.1f} N on {z['thing']} at {z['t']:.3f} s in {z['phase']}, {z['over_ms']:g} ms above {verdict.PRESS_N:g} N" + f", the hands pushed with {z['push_N']:.1f} N at most" * (z["push_N"] <= verdict.PRESS_N < z["peak_N"])
                                       for k, z in r["metrics"]["press"]["parts"].items() if k in PARTS and z["peak_N"] > a.over))
    if len(known) < len(runs):
        print(f"not recorded in {len(runs) - len(known)}. The old audit, once per 5 ms, saw bowl, plate and spoon on worktop, draining board and basin, held or not, in {len(old)} of them:")
        for n, r in sorted(old, key=lambda x: -x[0]):
            if n > a.over:
                print(words(r) + f"{n:.1f} N")


if __name__ == "__main__":
    main()
