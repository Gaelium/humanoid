"""Continuous footage of one planned G7 attempt, with the inherited recorder and overlay.

    python -m fable.clip TASK CELL SEED MODE [--variant NAME] [--tied] [--controller codex] [--name LABEL]

Writes ``.local/fable/clips/<label>.mp4`` with its trace CSV and JSON sidecar.
A refused request produces no film; the refusal summary is printed instead.
``--controller codex`` films the unchanged checkpoint controller on the same request (also on
a hardware variant), so a failure and a success of one request can be kept side by side.
"""
import argparse
import json
import os
from pathlib import Path

from robot import home_domain as domain
from robot.film import Capture
from robot.home import film

from . import execute, skills
from .g7 import plain, requests

ROOT = Path(os.environ.get("FABLE_ROOT") or Path(__file__).resolve().parents[1])


def label_for(task, cell, seed, mode, variant=None, tied=False, controller="fable"):
    parts = [task, cell, str(seed), mode] + ([variant] if variant else []) + (["tied"] if tied else [])
    return "-".join(parts + (["codex"] if controller == "codex" else []))


def record_control(task, cell, seed, mode, variant=None, name=None):
    """The unchanged checkpoint controller on the request; no film if it executes nothing."""
    from robot import home_transfer as transfer
    from . import control
    case = next(c for c in requests({task}, {cell}) if c["seed"] == seed)
    control.install_variant(variant)
    try:
        c = control.request(dict(case, **({"variant": variant} if variant else {})), mode)
        label = name or label_for(task, cell, seed, mode, variant, controller="codex")
        path = ROOT / ".local" / "fable" / "clips" / label
        path.parent.mkdir(parents=True, exist_ok=True)
        row = {}
        try:
            with Capture(path, label, c, False) as recorder:
                transfer.solve(c, row, recorder)
            filmed = True
        except IOError:             # the controller executed nothing (predicted clash): no frames
            filmed = False
            path.with_suffix(".partial.mp4").unlink(missing_ok=True)
    finally:
        control.install_variant(None)
    m = row.get("metrics", {})
    out = dict(label=label, controller="codex", outcome=row.get("outcome"), events=row["events"],
               executed=bool(m.get("executed")), filmed=filmed)
    path.with_suffix(".fable.json").write_text(json.dumps(plain(out), indent=1))
    return (path.with_suffix(".mp4") if filmed else None), out


def record(task, cell, seed, mode, variant=None, name=None, tied=False):
    case = next(c for c in requests({task}, {cell}) if c["seed"] == seed)
    case = dict(case, mode="M", **({"variant": variant} if variant else {}), **({"tied": True} if tied else {}))
    room = domain.conditions(case)
    skill = skills.make(case, room)
    program = skill.plan() if skill is not None else None
    if program is None:
        return None, (skill.summary() if skill is not None else {})
    c = dict(program.c, mode=mode)
    program.c = c
    label = name or label_for(task, cell, seed, mode, variant, tied)
    path = ROOT / ".local" / "fable" / "clips" / label
    path.parent.mkdir(parents=True, exist_ok=True)
    row = {}
    with Capture(path, label, c, False) as recorder:
        execute.run(c, program, row, recorder, film)
    out = dict(label=label, outcome=row["outcome"], events=row["events"], notes=program.notes,
               duration=program.duration)
    path.with_suffix(".fable.json").write_text(json.dumps(plain(out), indent=1))
    return path.with_suffix(".mp4"), out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("task")
    ap.add_argument("cell")
    ap.add_argument("seed", type=int)
    ap.add_argument("mode")
    ap.add_argument("--variant")
    ap.add_argument("--name")
    ap.add_argument("--tied", action="store_true", help="both lifts commanded identically")
    ap.add_argument("--controller", default="fable", choices=("fable", "codex"))
    a = ap.parse_args()
    if a.controller == "codex":
        print(*record_control(a.task, a.cell, a.seed, a.mode, a.variant, a.name))
    else:
        print(*record(a.task, a.cell, a.seed, a.mode, a.variant, a.name, a.tied))
