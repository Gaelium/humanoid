"""Request sets. Every room is stored in full, so a set does not depend on generator code that may drift.

    python -m score.sets check            hashes of the sets against score/scenes/index.json
    python -m score.sets dev              writes score/scenes/dev150.json. Done once; refuses to do it again
    python -m score.sets final --out DIR  writes a new final set outside the repository and its hash inside

``dev150``      150 development requests, 10 per task, 75 in familiar and 75 in unfamiliar rooms. Look at them freely.
``final1500``   100 per task, 25 per cell. Outside the repository, opened only for a claim. The seeds come from a
               random salt inside the file, so the committed generator cannot rebuild it.
``homesone``.. the public G7 requests, for old rows only.

Cells: same (familiar room), item (familiar room, other object), room (unfamiliar room), both. Rooms come from
``robot.home_holdout.unseen``, the generator of the G7 comparison. No scene was dropped or drawn again.
"""
import argparse
import copy
import datetime
import hashlib
import json
import os
from pathlib import Path
import secrets

ROOT = Path(__file__).resolve().parents[1]
SCENES = Path(__file__).resolve().parent / "scenes"
INDEX = SCENES / "index.json"
CELLS = ("same", "item", "room", "both")
FAMILIAR = ("same", "item")
DEV, FINAL = "dev150", "final1500"
DEV_ORIGIN = 61_000_000
G7 = ("homesone", "homestwo", "homesthree", "homesfour", "homesfive")
_cache = {}


def case(task, cell, seed):
    from fable.control import TASK_OPTIONS
    from robot import home_holdout as rooms
    room = rooms.unseen(task, seed, cell)
    margin = min(rooms.structural_margins(room))
    if margin < 0.:
        raise ValueError(f"{task} {cell} {seed} does not fit together ({1000 * margin:.1f} mm). Do not draw it again: fix the generator")
    # cohort.requests drops these options, and plates, bowls and spoons then fail for want of a load reading.
    return dict(task=task, cell=cell, seed=seed, options=TASK_OPTIONS.get(task, {}), room=room)


def dev_cells(j):
    """Ten cells for task j: two of each, one more familiar and one more unfamiliar. The first two differ in room."""
    order = [("same", "room"), ("item", "both"), ("both", "same"), ("room", "item")][j % 4]
    rest = [c for c in CELLS if c not in order]
    more = (("same", "item")[j % 2], ("room", "both")[(j // 2) % 2])
    return [*order, *rest, *order, *rest, *more]


def dev():
    from robot.home_layout import FULL
    cells = [dev_cells(j) for j in range(len(FULL))]
    return [case(task, cells[j][k], DEV_ORIGIN + 100 * k + 4 * j + CELLS.index(cells[j][k]))
            for k in range(10) for j, task in enumerate(FULL)]


def final(salt):
    """Seeds from 100,000,000 up: clear of G7, dev150 and every reserved range below that."""
    from robot.home_layout import FULL
    out = []
    for k in range(25):
        for task in FULL:
            for cell in CELLS:
                x = hashlib.sha256(f"{salt}|{task}|{cell}|{k}".encode()).digest()
                out.append(case(task, cell, 100_000_000 + int.from_bytes(x[:8], "big") % 1_900_000_000))
    if len({c["seed"] for c in out}) != len(out):
        raise ValueError("Repeated seed")
    return out


def store(path, name, salt, cases):
    text = json.dumps(dict(name=name, salt=salt, created=datetime.date.today().isoformat(), cases=cases), sort_keys=True)
    with open(path, "x") as f:                          # frozen: an existing set is never replaced
        f.write(text.replace('{"cell"', '\n{"cell"') + "\n")
    index = json.loads(INDEX.read_text()) if INDEX.exists() else {}
    if name in index:
        raise ValueError(f"{name} is already in the index")
    index[name] = dict(sha256=hashlib.sha256(path.read_bytes()).hexdigest(), cases=len(cases))
    INDEX.write_text(json.dumps(index, indent=1, sort_keys=True) + "\n")
    return index[name]


def path_of(name):
    if name == DEV:
        return SCENES / f"{name}.json"
    if os.environ.get("SCORE_FINAL"):
        return Path(os.environ["SCORE_FINAL"])
    for p in ROOT.parents:                              # work/final from a worktree and from a simq export
        if (p / "final" / f"{name}.json").exists():
            return p / "final" / f"{name}.json"
    raise FileNotFoundError(f"{name}.json is on the machine that generated it, in work/final")


def read(name, claim=None):
    if name == FINAL and not (isinstance(claim, str) and len(claim.strip()) >= 20):
        raise PermissionError(f"{FINAL} is opened only for a claim: give its commit and the claim itself in 'claim'")
    if name not in _cache:
        path = path_of(name)
        data = path.read_bytes()
        if hashlib.sha256(data).hexdigest() != json.loads(INDEX.read_text())[name]["sha256"]:
            raise ValueError(f"{path} is not the frozen set")
        _cache[name] = json.loads(data)
    if name == FINAL:
        book = path_of(name).with_name("opened.jsonl")  # who opened it, once per claim
        if claim not in (json.loads(x)["claim"] for x in (book.read_text().splitlines() if book.exists() else ())):
            with open(book, "a") as f:
                f.write(json.dumps(dict(claim=claim, at=datetime.datetime.now().isoformat(timespec="seconds"))) + "\n")
    return _cache[name]


def identity(name, index):
    """What a request is, for a run that left no record. Opens no final set: its order is that of ``final``."""
    from robot.home_layout import FULL
    if name == FINAL:
        task, cell, seed = FULL[index // len(CELLS) % len(FULL)], CELLS[index % len(CELLS)], None
    else:
        task, cell, seed = (request(name, index)[k] for k in ("task", "cell", "seed"))
    return dict(set=name, index=index, task=task, cell=cell, familiar=cell in FAMILIAR, seed=seed)


def request(name, index, claim=None):
    """One request as the runner needs it. Nothing here goes to a controller as it is."""
    if name in G7:
        from fable import g7
        from robot import home_domain as domain
        old, = [r for r in g7.requests(blocks=[G7.index(name)]) if r["index"] == index]
        from fable.control import TASK_OPTIONS
        c = dict(task=old["task"], cell=old["cell"], seed=old["seed"], options=TASK_OPTIONS.get(old["task"], {}),
                 room=domain.conditions(dict(old, mode="M")))
    else:
        c = copy.deepcopy(read(name, claim)["cases"][index])
    return dict(c, set=name, index=index, familiar=c["cell"] in FAMILIAR)


def salt(name, claim=None):
    return read(DEV if name in G7 else name, claim)["salt"]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("do", choices=("check", "dev", "final"))
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()
    if a.do == "check":
        for name, z in json.loads(INDEX.read_text()).items():
            try:
                same = hashlib.sha256(path_of(name).read_bytes()).hexdigest() == z["sha256"]
            except FileNotFoundError as e:
                same = e
            print(name, z["cases"], "requests,", "as frozen" if same is True else same or "CHANGED")
    elif a.do == "dev":
        print(store(SCENES / f"{DEV}.json", DEV, secrets.token_hex(16), dev()))
    else:
        if a.out is None or ROOT in (a.out.resolve(), *a.out.resolve().parents):
            raise SystemExit("--out must be a folder outside the repository")
        a.out.mkdir(parents=True, exist_ok=True)
        key = secrets.token_hex(16)
        path = a.out / f"{FINAL}.json"
        print(store(path, FINAL, key, final(key)))
        path.chmod(0o400)


if __name__ == "__main__":
    main()
