"""The candidate of package 3, round 4, in one place, and the job lists made from it. It writes text and asks nothing of the request sets, so it can't open one.

    python -m plant.candidate dev > plant/jobs/r4.jsonl             both controllers on dev150, 300 jobs
    python -m plant.candidate claim > plant/jobs/claim-r4.jsonl     candidate and baseline, both controllers, on once01, 600 jobs, for score.sets claim

How the lead uses the second list (score/sets.py, once sets), after the candidate is merged and a separate agent has checked it:
  1. Freeze a commit REV that holds the merged code, score/scenes/index.json with once01 not yet claimed, and this list.
  2. python -m score.sets claim once01 --commit REV --jobs plant/jobs/claim-r4.jsonl --say "SENTENCE" --out claimed.jsonl. This opens the set, once and for good. The sentence names
     the options, the condition and the column, for example: with the options of plant/candidate.py each controller delivers more with touch at firstbuild than the baseline does.
  3. Commit score/scenes/index.json, then python -m simq submit --batch NAME --track pkg2 --commit REV --entry score.run:one --jobs claimed.jsonl
  4. python -m score.table NAME, and score.table compare of the two sides of each controller. Whoever checks the claim submits claimed.jsonl again under another name.
A job of the list may not be changed: the claim holds the hash of each. Beside every number of the camera: the top of a side counter is taken as level where the picture does not show
it, and thin objects standing on it are mostly not seen (ASSUMED, score/controllers.py).
"""
import json
import sys

OPTIONS = dict(feel=dict(beside=.015, net=True), centre=True, gentle=True, guard=dict(watch=True))        # the guard only watches: it writes down when it would have stopped
BOTH = dict(roomy=True, wide=dict(near=True), land=1.8)
SIDE = dict(ample=True, edge=True)
PLANNER = dict(known=dict(BOTH, **SIDE), camera=dict(BOTH, **SIDE, cabinet=True, rears=True, tops=True, board=True, mug="either"))
CONDITIONS = ["none", "mid", "firstbuild", "firstbuild-high"]


def jobs(name, base=False):
    """base: the baseline too, which has no option at all."""
    for index in range(150):
        for controller, planner in PLANNER.items():
            job = dict(set=name, index=index, controller=controller, conditions=CONDITIONS, contacts="all")
            yield dict(job, planner=planner, options=OPTIONS)
            if base:
                yield job


if __name__ == "__main__":
    for job in dict(dev=lambda: jobs("dev150"), claim=lambda: jobs("once01", True))[sys.argv[1]]():
        print(json.dumps(job))
