"""A study entry: runs of score.run with a broken load cell. Nothing in the world changes, only Reading.wrist_N.

    python -m simq smoke --entry plant.faults:one --params '{... a job of score.run ..., "study": true, "fault": {"kind": "gone", "hand": "a", "from_s": 30}}'

Kinds: gone (no value), nan, dead (0 N), stuck (the value it had). Copied from study_gentle/trace.py (Cell) at 7ebcbb6, whose other kinds stayed there.
A study in every case: "study" has to stand in the job, so score.table never counts such a run.
"""
from dataclasses import replace
from unittest.mock import patch

from score import run

KINDS = dict(gone=lambda now, held: None, nan=lambda now, held: float("nan"), dead=lambda now, held: 0., stuck=lambda now, held: held)


class Cell:
    def __init__(self, robot, kind, hand="ab", from_s=0.):
        self.kind, self.hand, self.since, self.held, self.read = KINDS[kind], hand, from_s, None, robot._read
        robot._read = self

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
