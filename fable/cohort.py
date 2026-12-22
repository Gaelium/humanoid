"""Frozen request sets of the Fable line ("cohorts"), usable by both controllers.

A cohort is one JSON file under ``fable/scenes/``. It stores every room in
full (the dictionary the inherited scene builder reads), so the evaluation
depends on the frozen file and not on generator code that could drift::

    {"name": ..., "created": ..., "generator_sha256": ..., "families": [...],
     "cases": [{"task": ..., "cell": <family>, "seed": ..., "room": {...}}, ...]}

The inherited controller resolves a request through
``robot.home_domain.conditions`` and, for its registered held-out cohort,
through ``robot.home_holdout.unseen(task, seed, cell)``. ``install`` replaces
that one function in the running process so the unchanged Codex code plans
and executes in the frozen Fable rooms. No inherited file is edited.
"""
import copy
import hashlib
import json
import os
from pathlib import Path

# A frozen batch copy of this package has no scene files: read them from the checkout.
SCENES = Path(os.environ.get("FABLE_ROOT") or Path(__file__).resolve().parents[1]) / "fable" / "scenes"
# Settings of the registered G7 comparison (``scenes/homes*.json`` "common").
COMMON = dict(model="home_transfer", design="outboard155", low_return=True, swing=True, short_end="ab",
              repark=True, compact=True, summary=True, routes=True, cohort="unseen1")
_installed = {}


def path(name):
    return SCENES / f"{name}.json"


def read(name):
    return json.loads(path(name).read_text())


def sha256(name):
    return hashlib.sha256(path(name).read_bytes()).hexdigest()


def requests(name, tasks=None, cells=None):
    """Requests in file order, shaped like the G7 requests of ``fable.g7.requests``."""
    out = []
    for index, case in enumerate(read(name)["cases"]):
        if tasks and case["task"] not in tasks:
            continue
        if cells and case["cell"] not in cells:
            continue
        out.append(dict(COMMON, task=case["task"], cell=case["cell"], seed=case["seed"], block=name, index=index,
                        fxcohort=name))
    return out


def install(name):
    """Serve the frozen rooms of ``name`` to every controller in this process."""
    from robot import home_holdout

    if _installed.get("name") == name:
        return
    rooms = {(c["task"], c["seed"]): c["room"] for c in read(name)["cases"]}
    if len(rooms) != len(read(name)["cases"]):
        raise ValueError("Repeated request in cohort")

    def frozen(task, seed, cell):
        room = copy.deepcopy(rooms[(task, seed)])
        if room["item"] != task:
            raise ValueError("Room belongs to another task")
        return room

    if "original" not in _installed:
        _installed["original"] = home_holdout.unseen
    home_holdout.unseen = frozen
    _installed["name"] = name


def restore():
    from robot import home_holdout

    if "original" in _installed:
        home_holdout.unseen = _installed.pop("original")
    _installed.pop("name", None)
