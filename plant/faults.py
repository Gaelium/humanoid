"""A study entry: runs of score.run with a broken load cell. Nothing in the world changes, only Reading.wrist_N.

    python -m simq smoke --entry plant.faults:one --params '{... a job of score.run ..., "study": true, "fault": {"kind": "gone", "hand": "a", "from_s": 30}}'
    python -m simq smoke --entry plant.faults:phases --params '{... the same with ONE condition ..., "study": true, "kinds": ["dead", "stuck", "noisy", "gone"]}'
    python -m plant.faults BEFORE AFTER         what two lists of ``phases`` did, the second with other options or another commit: how hard the hand pressed, and how the runs ended

Kinds: gone (no value), nan, dead (0 N), stuck (the value it had), noisy (white noise of ``size`` N more on every new value), tenth (a tenth of the force). The first four are copied from
study_gentle/trace.py (Cell) at 7ebcbb6, the last two from the separate check of 26 December 2026 (check_plant_five/entries.py, Broken, at d8f8801).
``phases`` runs the request once as it is, takes the middle of every phase of that run, "+" phases too, each at its first time and "+feel edge" at its third as well, and runs it again with
the cell broken from there on, once per kind and phase. Until then the run is the same. The hands that break are both.
A study in every case: "study" has to stand in the job, so score.table never counts such a run.
"""
from collections import Counter
from dataclasses import replace
import sys
from unittest.mock import patch

import numpy as np

from score import closed, conditions, run

KINDS = dict(tenth=lambda now, held: .1 * now, gone=lambda now, held: None, nan=lambda now, held: float("nan"), dead=lambda now, held: 0., stuck=lambda now, held: held)


class Cell:
    def __init__(self, robot, kind, hand="ab", from_s=0., size=2.):
        self.kind, self.hand, self.since, self.held, self.read = KINDS.get(kind, self.noisy), hand, from_s, None, robot._read
        self.size, self.said, self.rng = size, {}, np.random.default_rng(20261226)
        robot._read = self

    def noisy(self, now, held):
        """The live cell gives each value twice. So does this one."""
        if now not in self.said:
            self.said = {**dict(list(self.said.items())[-3:]), now: now + self.size * self.rng.normal()}
        return self.said[now]

    def __call__(self):
        r = self.read()
        if r.t < self.since:
            return r
        self.held = self.held or dict(r.wrist_N)
        return replace(r, wrist_N={k: self.kind(f, self.held[k]) if k in self.hand else f for k, f in r.wrist_N.items()})


def one(p):
    p = dict(p)
    fault, build = p.pop("fault"), run.build
    if not p.get("study"):
        raise ValueError('A run with a planted fault is a study: "study": true')

    def built(*a, **kw):
        robot = build(*a, **kw)
        Cell(robot, **fault)
        return robot
    with patch.object(run, "build", built):
        out = run.one(p)
    for r in out["runs"]:
        r["fault"] = fault
    return out


def spans(player):
    """[(phase, s, s)] of one run as it was commanded."""
    out = []
    for x in player.commands:
        c = closed.command(x)
        if not out or out[-1][0] != c.phase:
            out.append([c.phase, c.t, c.t])
        out[-1][2] = c.t
    return out


def phases(p):
    p = dict(p)
    kinds, size, (base,) = p.pop("kinds"), p.pop("size", 2.), p["conditions"]
    if not p.get("study"):
        raise ValueError('A run with a planted fault is a study: "study": true')
    check, build, built_for, seen, now = closed.Closed.check, run.build, run.Built, {}, {}

    def checked(box, runs):
        seen.update({x.name: spans(x) for x in runs})
        return check(box, runs)
    with patch.object(closed.Closed, "check", checked):
        out = run.one(p)
    if not out["runs"][0]["executed"]:
        return out
    count, faults = Counter(), {}
    for phase, a, b in seen[base]:
        if b - a < .1:
            continue
        count[phase] += 1
        if count[phase] == 1 or phase == "+feel edge" and count[phase] == 3:
            for kind in kinds:
                name = phase + " again" * (count[phase] > 1)
                faults[f"{base} {kind} {name}"] = dict(kind=kind, phase=name, from_s=round(.5 * (a + b), 3), size=size)

    class Named(built_for):
        def __init__(self, plan, room, errors, *more):
            now["name"] = errors.condition.name
            super().__init__(plan, room, errors, *more)

    def built(*a, **kw):
        robot, fault = build(*a, **kw), faults.get(now["name"])
        if fault:
            Cell(robot, fault["kind"], from_s=fault["from_s"], size=fault["size"])
        return robot
    names = {n: replace(conditions.CONDITIONS[base], name=n) for n in faults}
    with patch.dict(conditions.CONDITIONS, names), patch.object(run, "build", built), patch.object(run, "Built", Named):
        more = run.one(dict(p, conditions=list(faults)))
    for r in more["runs"]:
        r["fault"] = faults[r["condition"]["name"]]
    out["runs"] += more["runs"]
    for r in out["runs"]:
        r["metrics"].pop("track", None)
        (r["metrics"].get("notes") or {}).pop("path", None)
    return out


def pressed(r):
    """N: the hardest that a hand pressed the article on its support, or that a fingertip or any other part pressed on something. A scrubber or brush presses on purpose: press leaves it out"""
    m = r["metrics"]
    rows = [*(m.get("hits") or []), *((m.get("grazes") or {}).get("kept") or [])]
    return max([(m.get("press") or {}).get("peak_N") or 0., *(x["peak_N"] for x in rows if {x["part"][1:], x["thing"][1:]} != {"lpad", "rpad"})])


def main(before, after):
    from simq import store
    both = []
    for name in (before, after):
        rows = {}
        for x in store.results(name):
            if x["status"] != "done":
                print("NOT DONE", name, x["params"].get("index"), (x.get("error") or "")[-200:])
                continue
            for r in x["record"]["runs"]:
                rows[x["params"]["controller"], x["params"]["index"], r["condition"]["name"]] = r
        both.append(rows)
    told = Counter()
    for key in sorted(both[0].keys() & both[1].keys()):
        a, b = both[0][key], both[1][key]
        if "fault" not in a:
            print(f"{key[0]} {a['request']['task']} {key[1]}, {key[2]}: sound cell, {pressed(a):.1f} N -> {pressed(b):.1f} N, delivered with touch {a['delivered_with_touch']} -> {b['delivered_with_touch']}, "
                  f"the same end: {a['hashes']['final'] == b['hashes']['final']}")
            continue
        f = a["fault"]
        end = lambda r: f"stops: {r['metrics']['stopped']}" if r["metrics"].get("stopped") else "delivered" if r["delivered_with_touch"] else f"goes on, {r['cause']}"
        print(f"   {f['kind']:6s}{f['phase']:18s}{pressed(a):6.1f} N -> {pressed(b):6.1f} N   {end(a)}\n{'':44s}-> {end(b)}")
        for n, r in enumerate((a, b)):
            told[n, f["kind"], "runs"] += 1
            told[n, f["kind"], "above"] += pressed(r) > 10.
            told[n, f["kind"], "stopped"] += bool(r["metrics"].get("stopped"))
    for kind in dict.fromkeys(k for _, k, _ in told):
        a, b = ({what: told[n, kind, what] for what in ("runs", "above", "stopped")} for n in (0, 1))
        print(f"{kind}: {a['runs']} runs, above 10 N {a['above']} -> {b['above']}, stopped with a reason {a['stopped']} -> {b['stopped']}")


if __name__ == "__main__":
    main(*sys.argv[1:])
