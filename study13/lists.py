"""The job lists of study 13, camera, round 6 (plant/candidate6.py), and how they are read. Everything simulated. Only requests that were run before: the four open sets, and those of fresh7 that the
trials press and press2 of round 7 have run (plant/jobs/r7).

    python -m study13.lists trace > FILE            the runs of round 6 that press while the jaws close or the dish rises, once more with study13/trace.py
    python -m study13.lists under|deep|turns|over|whole  one form of FORMS on the 29 dishes of the two trials
    python -m study13.lists way|slant               the runs in which the feeling hand presses, with ``over`` of control/feel.py, with ``over`` and ``slant``
Entry study13.trace:one.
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


# The dishes of the trials press and press2: 29 of the 40 requests, drawn by the rule of plant/trial7.py, which asks for no result. All were run twice, with round 6 and with the step (p3m-press, p3m-press2; -again: other errors)
DISHES = 3, 10, 16, 17, 18, 20, 21, 22, 28, 30, 33, 34, 54, 58, 64, 66, 70, 71, 72, 76, 78, 82, 83, 84, 87, 93, 98, 113, 118
SET = dict(fade=.6, level=.016)                             # what press and press2 change for a dish: how it is set down
PACE = {"bowl": {"Place": .8, "Land": .6}, "bowl level": {"Lower": 1, "Land": .6}, "plate": {"Place": .8, "Land": .6}}
LONGER = {k: dict(v, **({} if "level" in k else {"Grip": .3})) for k, v in PACE.items()}
FORMS = {
    "under": dict(options=dict(gentle=dict(SET, under=.008)), planner=dict(pace=LONGER)),
    "deep": dict(options=dict(gentle=dict(SET, overlap=.005)), planner=dict(pace=PACE)),
    "turns": dict(options=dict(gentle=dict(SET, turns=1.4)), planner=dict(pace={k: dict(v, **({} if "level" in k else {"Grip": 1.3})) for k, v in PACE.items()})),
    "over": dict(options=dict(feel=dict(candidate.OPTIONS["feel"], over=True))),
    "whole": dict(options=dict(gentle=dict(SET, under=.008), feel=dict(candidate.OPTIONS["feel"], over=True, slant=True)), planner=dict(pace=LONGER)),
}


# Runs of round 6 in which the feeling hand presses a dish by more than 10 N on its way from the entry to the place where it feels: (set, index, draw, conditions)
WAY = (("fresh7", 71, 0, ["firstbuild"]), ("fresh7", 82, 0, ["firstbuild"]), ("fresh7", 118, 0, ["firstbuild"]), ("fresh7", 70, 1, ["firstbuild"]), ("fresh7", 98, 1, ["firstbuild"]),
       ("fresh7", 118, 1, ["firstbuild"]), ("fresh7", 82, 1, ["firstbuild"]), ("fresh7", 87, 1, ["firstbuild", "firstbuild-high"]), ("fresh7", 76, 1, ["firstbuild", "firstbuild-high"]),
       ("dev150", 137, 0, ["firstbuild"]), ("once02", 48, 0, ["firstbuild-high"]), ("once02", 63, 0, ["firstbuild"]), ("once02", 78, 0, ["firstbuild"]), ("once02", 123, 0, ["firstbuild"]),
       ("once03", 93, 0, ["firstbuild"]))


def way(**more):
    """Those with round 6 and the switch ``over`` of control/feel.py, which is off in round 6 and was never tried on them. slant=True: and with that one."""
    return [job(s, i, c, dict(feel=dict(candidate.OPTIONS["feel"], over=True, **more)), **(dict(draw=d) if d else {})) for s, i, d, c in WAY]


def form(name, requests=None, **more):
    """One form on the dishes of the two trials."""
    return [job("fresh7", i, **FORMS[name], **more) for i in requests or DISHES]


if __name__ == "__main__":
    for x in dict(trace=trace, way=way, slant=lambda: way(slant=True), **{k: lambda k=k: form(k) for k in FORMS})[sys.argv[1]]():
        print(json.dumps(x))
