"""Public G7 requests that nobody has used for this project's controllers: which they are, and a fixed way to draw some of them. Development only.

    python -m plant.unseen used             writes plant/jobs/used-g7.json: every public request that stands in a job of the queue, of any track, or in attempts.jsonl
    python -m plant.unseen draw 40          prints the first 40 one-arm requests of the draw

THE RULE, written down on 25 December 2026 before any of these requests was planned or run, for the question whether ample and edge (control/ample.py, control/edge.py) help the
camera on requests that nobody looked at. From the public sets homesthree (from index 60 on, because the study of the sideways error had 0 to 59 before it), homesfour and homesfive:
drop every request in used-g7.json, keep the one-arm tasks of fable.skills.SINGLE, order the rest by sha256("pkg3-r4|SET|INDEX"), and take one of each task in turn, the tasks in
the order of SINGLE, until there are enough. Nothing about a room, a program or a result goes into it. A request that is refused or fails for another reason stays in.

THE DECISION, fixed before the runs too: 40 requests, controller camera, conditions none and firstbuild, the candidate with and without ample and edge, both from one commit. The two
stay in the candidate for the camera only if they deliver more with touch as a first build and not less without errors.

The queue's list has only what went through the queue. Requests that somebody planned or tried by hand and logged nowhere can't be known; the generator is public.
"""
import hashlib
import json
from pathlib import Path
import re
import sys

SETS, FROM = ("homesthree", "homesfour", "homesfive"), dict(homesthree=60)
LOOKED = dict(homesfive=(66, 158))      # their side counters were looked at for control/see.py, without a run
USED = Path(__file__).resolve().parent / "jobs/used-g7.json"


def named(x):
    """Every (set, index) that a job's parameters name, however deep."""
    if isinstance(x, dict):
        name = x.get("set") or x.get("block")
        if isinstance(name, str) and name in SETS and isinstance(x.get("index"), int):
            yield name, x["index"]
        for v in x.values():
            yield from named(v)
    elif isinstance(x, list):
        for v in x:
            yield from named(v)


def used():
    """Asks the queue, read only."""
    from simq import store
    found = {name: set(LOOKED.get(name, ())) for name in SETS}
    with store.connect() as db:
        for params, in db.execute("SELECT params FROM jobs WHERE params LIKE '%homes%'"):
            for name, index in named(json.loads(params)):
                found[name].add(index)
    for text in Path("attempts.jsonl").read_text().splitlines():
        for name, numbers in re.findall(r"(homesthree|homesfour|homesfive),? (?:requests? )?((?:\d+(?:, | and )?)+)", text):
            found[name] |= {int(n) for n in re.findall(r"\d+", numbers)}
    return {k: sorted(v) for k, v in found.items()}


def draw(count):
    from fable import g7, skills
    gone = json.loads(USED.read_text())
    from score.sets import G7
    pool = {task: [] for task in skills.SINGLE}
    for name in SETS:
        for r in g7.requests(blocks=[G7.index(name)]):
            if r["task"] in pool and r["index"] >= FROM.get(name, 0) and r["index"] not in gone[name]:
                pool[r["task"]].append((hashlib.sha256(f"pkg3-r4|{name}|{r['index']}".encode()).hexdigest(), name, r["index"]))
    lists = [sorted(x) for x in pool.values()]
    return [lists[k % len(lists)][k // len(lists)][1:] for k in range(count)]


if __name__ == "__main__":
    if sys.argv[1] == "used":
        USED.write_text(json.dumps(used()) + "\n")
    else:
        for name, index in draw(int(sys.argv[2])):
            print(json.dumps(dict(set=name, index=index)))
