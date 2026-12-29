"""The job lists of study 13, camera, round 6 (plant/candidate6.py), and how they are read. Everything simulated. Only requests that were run before: the four open sets, and those of fresh7 that the
trials press and press2 of round 7 have run (plant/jobs/r7).

    python -m study13.lists trace > FILE            the runs of round 6 that press while the jaws close or the dish rises, once more with study13/trace.py
"""
import hashlib
import json
import sys

from plant import candidate, candidate6

SETS = "dev150", "once01", "once02", "once03"
STORED = "p3j-r6", "once02-r6", "once03-r6", "p3m-press", "p3m-press2"


def job(name, index, conditions=None, options=None, planner=None, **more):
    return dict(set=name, index=index, controller="camera", conditions=list(conditions or candidate.CONDITIONS), contacts="all", options=dict(candidate.OPTIONS, **(options or {})),
                planner=dict(candidate6.PLANNER["camera"], **(planner or {})), **more)


def stored():
    """{(set, index, condition): run} of the bowls and plates that round 6 has run, without the arms with a step of round 7."""
    from simq import store
    out = {}
    for name in STORED:
        with open(store.HOME / "results" / f"{name}.jsonl") as f:
            for x in map(json.loads, f):
                p = x["params"]
                if p["controller"] != "camera" or not (p.get("planner") or {}).get("force") or "pace" in p["planner"]:
                    continue
                for r in (x.get("record") or {}).get("runs", ()):
                    if r["request"]["task"] in ("bowl", "plate"):
                        out[p["set"], p["index"], r["condition"]["name"]] = r
    return out


def drawn(k):
    return hashlib.sha256(f"study13|{k[0]}|{k[1]}".encode()).hexdigest()


def press(r, part=None):
    x = r["metrics"].get("press") or {}
    return float((x if part is None else (x.get("parts") or {}).get(part, {})).get("peak_N") or 0.)


def trace():
    """Every delivered run of round 6 that pressed above 10 N before the dish was up, by request: the first 40 of the 51 by a hash."""
    todo = {}
    for (name, i, c), r in stored().items():
        if r["delivered_with_touch"] and press(r, "grasp") > 10.:
            todo.setdefault((name, i), []).append(c)
    return [job(*k, todo[k]) for k in sorted(todo, key=drawn)[:40]]


if __name__ == "__main__":
    for x in dict(trace=trace)[sys.argv[1]]():
        print(json.dumps(x))
