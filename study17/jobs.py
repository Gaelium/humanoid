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


LISTS = dict(lost23=lambda: lost("once02", "once03"), lost01=lambda: lost("dev150", "once01"), joint=joint, dishes=lambda: [job(*x) for s in ("press", "press2") for x in known(s)["run"]])

if __name__ == "__main__":
    for x in LISTS[sys.argv[1]]():
        print(json.dumps(x))
