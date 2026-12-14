"""Continuous footage of one planned G7 attempt, with the inherited recorder and overlay.

    python -m fable.clip TASK CELL SEED MODE [--variant NAME] [--name LABEL]

Writes ``.local/fable/clips/<label>.mp4`` with its trace CSV and JSON sidecar.
A refused request produces no film; the refusal summary is printed instead.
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


def record(task, cell, seed, mode, variant=None, name=None):
    case = next(c for c in requests({task}, {cell}) if c["seed"] == seed)
    case = dict(case, mode="M", **({"variant": variant} if variant else {}))
    room = domain.conditions(case)
    skill = skills.make(case, room)
    program = skill.plan() if skill is not None else None
    if program is None:
        return None, (skill.summary() if skill is not None else {})
    c = dict(program.c, mode=mode)
    program.c = c
    label = name or f"{task}-{cell}-{seed}-{mode}" + (f"-{variant}" if variant else "")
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
    a = ap.parse_args()
    print(*record(a.task, a.cell, a.seed, a.mode, a.variant, a.name))
