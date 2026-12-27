"""Would the rules for load cells (control/cells.py) stop runs that go well, and how soon do they notice a broken cell? From kept readings, without physics.

play     python -m plant.cells play BATCH [...] [--rules '{...}'] [--every N]: gives the rules the readings and commands of every run that plant.guard.one kept, and says when they stop.
         --every N: only each N-th reading, as a slower robot would have them
break    python -m plant.cells break BATCH [...] [--every N]: the same readings of the delivered runs as a first build with the cell of one hand broken from the middle of each phase on in which
         something goes by it: how long until it is noticed, by kind of fault and phase. What the arm does then, only a run can show (plant/faults.py)

Everything here is simulated.
"""
import argparse
from collections import defaultdict
from dataclasses import replace
import json
import zlib

import numpy as np

import control
from control import cells
from rig import api

from . import guard

KINDS = "dead", "stuck", "noisy", "gone"


class Tape:
    """In the place of the controller: the commands of a kept run, one after the other. The parts are those of the real controller, which say what goes by the cells."""

    def __init__(self, file, every=1):
        read, sent, phase, (prog, spec, kin), options = guard.loaded(file)
        self.spec, self.kin, self.every, self.log = spec, kin, every, {}
        real = control.make(prog, spec, kin, **{k: v for k, v in options.items() if k not in ("guard", "cells")})
        self.prog, self.parts, self.arms = real.prog, getattr(real, "parts", ()), getattr(real, "arms", "")
        self.step_s, self.ticks, self.k, self.n = spec.period_s, real.ticks, 0, 0
        self.read, self.sent, self.phase = read, sent, phase

    def step(self, reading):
        """What was in force for the last ``every`` ticks counts as one command: its goals are those of the last tick."""
        n = min(self.n + self.every, len(self.sent)) - 1
        self.k += int(np.sum(np.char.find(self.phase[self.n:n + 1].astype(str), "+") != 0))
        self.n = n + 1
        x = self.sent[n]
        jaw = {k: api.Grip(x[13 + i], None if np.isnan(x[15 + i]) else x[15 + i]) for i, k in enumerate("ab")}
        return api.Command(t=x[0], q=dict(a=x[1:7], b=x[7:13]), jaw=jaw, base=(x[17], x[18]), phase=str(self.phase[n]))


def lived(tape, rules, fault=None):
    """-> (s, phase, reason) of the stop, or None. ``fault``: (kind, hand, from s)"""
    c = cells.Checked(tape, tape.spec, tape.kin, rules)
    held, rng, last = None, np.random.default_rng(1), None
    for n in range(0, min(len(tape.read), len(tape.sent)), tape.every):
        r = guard.reading(tape.read[n])
        if fault and r.t >= fault[2]:
            kind, hand, _ = fault
            now = r.wrist_N[hand]
            held = now if held is None else held
            if kind == "noisy":
                last = (now, now + 2. * rng.normal()) if last is None or last[0] != now else last
            r = replace(r, wrist_N={**r.wrist_N, hand: dict(dead=0., stuck=held, gone=None, noisy=last and last[1])[kind]})
        c.step(r)
        if c.leaving is not None:
            return r.t, c.note["phase"], c.note["stopped"], c
    return None if fault else (None, None, None, c)


def play(batches, rules, every):
    good, stopped, bad, most, least = 0, 0, 0, defaultdict(float), np.inf
    for p, r, file in guard.kept(batches):
        t, phase, why, c = lived(Tape(file, every), rules)
        good += r["delivered_with_touch"]
        stopped += bool(r["delivered_with_touch"] and why)
        bad += bool(not r["delivered_with_touch"] and why)
        if r["delivered_with_touch"]:
            note = c.log["cells"]
            most["behind_mm"] = max(most["behind_mm"], note.get("behind_mm", 0.))
            for x in note["jumps_N"].values():
                for k, v in x.items():
                    most[k + "_N"] = max(most[k + "_N"], v)
            for rose, left in note["touches"]:
                most["left_N"], most["touches"] = max(most["left_N"], abs(left or 0.)), most["touches"] + 1
                least = min(least, rose)
        if why:
            print(f"  {p['controller']} {r['request']['task']} {r['request']['index']} of {p['set']}, {r['condition']['name']}: {'DELIVERED' if r['delivered_with_touch'] else 'not delivered, ' + str(r['cause'])}; "
                  f"stops at {t:.2f} s in {phase}: {why}")
    print(f"{good} delivered runs, {stopped} of them stopped for nothing; {bad} of the others stopped; every {every}th reading ({5 * every} ms); most in delivered runs: {dict(most)}, and the weakest touch rose to {least} N")


def broken(batches, rules, every):
    late, missed, runs = defaultdict(list), defaultdict(int), 0
    for p, r, file in guard.kept(batches):
        if not r["delivered_with_touch"] or r["condition"]["name"] != "firstbuild":
            continue
        runs += 1
        tape = Tape(file, every)
        last = {k: x[-1][0] for k, x in cells.uses(tape).items()}
        t0 = tape.read[:len(tape.phase), 0]
        cut = np.flatnonzero(np.r_[True, tape.phase[1:] != tape.phase[:-1]])
        done = set()
        for a, b in zip(cut, np.r_[cut[1:], len(tape.phase)]):
            name = str(tape.phase[a])
            seg = tape.prog.index(round(max(0, np.sum(np.char.find(tape.phase[:a + 1].astype(str), "+") != 0) - 1) * tape.step_s, 7))
            for hand, until in last.items():
                if seg > until or (name, hand) in done or b - a < 20:
                    continue
                done.add((name, hand))
                at = float(t0[(a + b) // 2])
                for kind in KINDS:
                    out = lived(Tape(file, every), rules, (kind, hand, at))
                    if out is None:
                        missed[kind, name] += 1
                    else:
                        late[kind, name].append((out[0] - at, out[1], out[2]))
    print(f"{runs} delivered runs, every {every}th reading ({5 * every} ms). s until noticed: middle, longest; * noticed in a later phase")
    names = sorted({n for _, n in [*late, *missed]})
    for name in names:
        print(f"  {name:12s}" + "".join(f"{k:>7s} {len(late[k, name]):3d}/{len(late[k, name]) + missed[k, name]:<3d}" + (f"{np.median([x[0] for x in late[k, name]]):5.2f} {max(x[0] for x in late[k, name]):5.2f}{'*' if any(x[1] != name for x in late[k, name]) else ' '}"
                                        if late[k, name] else " " * 12) for k in KINDS))
    return late, missed


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("do", choices=("play", "break"))
    ap.add_argument("batches", nargs="+")
    ap.add_argument("--rules", type=json.loads, default={})
    ap.add_argument("--every", type=int, default=1)
    a = ap.parse_args()
    dict(zip(("play", "break"), (play, broken)))[a.do](a.batches, cells.Settings(**a.rules), a.every)


if __name__ == "__main__":
    main()
