"""Job lists of study 17: what is left of the failures of round 6, camera, simulated. Entry study17.sight:one, all marked as studies.

    python -m study17.jobs NAME > jobs.jsonl

The base is candidate 7 (plant/candidate7.py) with its planner switch edge off and the option sight on. "Before" are the stored runs of round 6 and of candidate 7 on the same requests: without edge the
program is the same, only the time of thinking is shorter.

WRITTEN BEFORE THE LISTS RAN (29 December 2026), after one smoke run (mug once03 16 at firstbuild, delivered; no controller had done that)
lost23  every request of once02 and once03 that has a plan and that round 6 loses as a first build: 36. The option was made on dev150 and once01 (int-study7), so for it these are new, but they are chosen because
        they fail, and nothing here is a rate. DECIDES whether a second picture is worth asking the lead for. Round 6: none 33, mid 20, firstbuild 0, firstbuild-high 16 of 36. Steps of candidate 7 win about 8
        of them already. EXPECTED at firstbuild 25 to 28 of 36, mid 27 to 30. Not: bin 11 and 56 and plate 63 of once03 (a wall that nobody saw), once02 16, once03 15.
lost01  the same of dev150 and once01: 26, about 11 of them among those on which the option was made. Round 6: none 24, mid 17, firstbuild 0, firstbuild-high 7 of 26. EXPECTED at firstbuild 18 to 20 of 26.
joint   the 30 requests of the joint trial of round 7 (two of each task, drawn by a rule, already run by round 6 and candidate 7) less the 8 without a plan. DECIDES whether it loses what is delivered today, and
        gives the only rate that no choice has bent. Candidate 7: none 22, mid 21, firstbuild 20, firstbuild-high 20 of 30. EXPECTED at firstbuild 21 or 22, none 22, at most one run lost of 88.
dishes  the 40 requests of the trials of press and press2 (bowls, plates, bins and mugs in the order of the committed rule, all with a plan). Round 6: none 38, mid 32, firstbuild 30, firstbuild-high 36 of 40; delivered
        above 10 N 39 of 160 runs. DECIDES the same for the tasks that press. EXPECTED at firstbuild 36, mid 37, presses 30 to 40.
nearer  the second idea, the planner switch nearer alone on top of candidate 7, entry score.run:one: the 26 refused requests of the four open sets that are no shelves, and the 8 refused ones of the joint draw. Where the first
        frame gives a plan the switch does nothing, so no request that is played today can change. DECIDES whether a frame from farther in is worth a trial. Plans on paper before: spoons dev150 79, once02 19, once03 109 and sinks
        once01 87, once02 57 plan with it; plate dev150 108, hand-overs once03 55 and 115, bin once03 146 and sink once03 147 don't (115 and 146 would with a frame from .6 m farther back). EXPECTED: these five delivered at none
        and mid, four at firstbuild, and one of the 8 of the joint draw.
turned  one request of each task that sight won as a first build in lost23, the first by set and number, 11 in all: the camera is not moved but turned by the same error (study17/sight.py). DECIDES whether the gain hangs on
        the way the simulation makes the error. Written after lost23 had been read (firstbuild 0 to 29 of 36). EXPECTED: 8 of 11 at firstbuild, 9 at mid.
"""
import json
import sys

from plant import candidate7, trial7

OPTIONS = dict(candidate7.OPTIONS, sight=True)
PLANNER = {k: v for k, v in candidate7.PLANNER["camera"].items() if k != "edge"}


def job(name, index, conditions=candidate7.CONDITIONS, options=OPTIONS, planner=PLANNER, **more):
    return dict(set=name, index=index, controller="camera", conditions=list(conditions), contacts="all", options=options, planner=planner, study=True, **more)


LOST = dict(dev150=[3, 28, 45, 47, 49, 57, 59, 75, 84, 105, 118, 136, 140], once01=[1, 3, 6, 9, 10, 28, 47, 51, 59, 109, 117, 130, 145],
            once02=[1, 3, 6, 9, 16, 39, 48, 62, 74, 87, 105, 111, 118, 145, 149], once03=[2, 3, 11, 15, 16, 28, 47, 48, 56, 59, 62, 63, 66, 69, 71, 104, 107, 137, 138, 148, 149])


def known(step):
    return json.loads((trial7.OUT / f"{step}.json").read_text())


def ran():
    """Every request that a trial of round 7 has run."""
    return [x for s in ("press", "press2", "carton", "dry", "loft", "beside", "deeper") for x in known(s)["run"]] + known("candidate7")["joint"]["run"]


def lost(*names):
    return [job(n, i) for n in names for i in LOST[n]]


def joint():
    """Without those that no controller could plan in the trial: nothing would move there."""
    from simq import store
    refused = {(x["params"]["set"], x["params"]["index"]) for x in store.results(known("candidate7")["joint"]["batch"]) if x["record"]["runs"][0]["refusal"]}
    return [job(*x) for x in known("candidate7")["joint"]["run"] if tuple(x) not in refused]


ALONE = dict(candidate7.PLANNER["camera"], nearer=True)        # with candidate 7 and nothing else
REFUSED = dict(dev150=[16, 24, 54, 79, 108, 114, 138, 144], once01=[19, 24, 54, 84, 87, 106, 114, 144], once02=[19, 24, 45, 49, 54, 57, 58, 84, 106, 114, 139, 144, 147], once03=[24, 46, 49, 54, 55, 58, 84, 108, 109, 114, 115, 117, 136, 144, 146, 147])


def nearer(options=candidate7.OPTIONS, planner=ALONE):
    """All but the shelves that round 6 refuses on the four open sets, and those of the joint draw of round 7 that candidate 7 refuses. A jar deep in a shelf goes out of the picture when the camera comes nearer."""
    from simq import store
    held = [(x["params"]["set"], x["params"]["index"]) for x in store.results(known("candidate7")["joint"]["batch"]) if x["record"]["runs"][0]["refusal"]]
    return [job(n, i, options=options, planner=planner) for n, i in dict.fromkeys([*((n, i) for n, xs in REFUSED.items() for i in xs if i % 15 != 9), *held])]


TURNED = [["once02", 1], ["once02", 3], ["once02", 6], ["once02", 39], ["once02", 74], ["once02", 87], ["once02", 105], ["once02", 118], ["once02", 145], ["once03", 2], ["once03", 11]]
LISTS = dict(nearer=nearer, turned=lambda: [job(n, i, ["mid", "firstbuild"], world=dict(turned=True)) for n, i in TURNED], lost23=lambda: lost("once02", "once03"), lost01=lambda: lost("dev150", "once01"), joint=joint, dishes=lambda: [job(*x) for s in ("press", "press2") for x in known(s)["run"]])

if __name__ == "__main__":
    for x in LISTS[sys.argv[1]]():
        print(json.dumps(x))
