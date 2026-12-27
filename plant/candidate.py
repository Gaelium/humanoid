"""The candidate of package 3, round 4, in one place, the claim about it, and the job lists made from it. It writes text and asks nothing of the request sets, so it can't open one.

    python -m plant.candidate dev > plant/jobs/r4.jsonl             both controllers on dev150, 300 jobs
    python -m plant.candidate claim > plant/jobs/claim-r4.jsonl     three sides, both controllers, on once01, 900 jobs, for score.sets claim: the candidate, the options of
                                                                    p3d-steps and the base controller without options
    python -m plant.candidate say                                   the claim, SAY below, for --say
    python -m plant.candidate again SIDE                            24 jobs of one side (candidate, steps or base) on 12 requests of dev150, chosen by the rule of ``again``

How the lead uses the second list (score/sets.py, once sets), after the candidate is merged and a separate agent has checked it:
  1. Freeze a commit REV that holds the merged code, score/scenes/index.json with once01 not yet claimed, and this list.
  2. python -m score.sets claim once01 --commit REV --jobs plant/jobs/claim-r4.jsonl --say "$(python -m plant.candidate say)" --out claimed.jsonl. This opens the set, once and for good.
  3. Commit score/scenes/index.json, then python -m simq submit --batch NAME --track pkg2 --commit REV --entry score.run:one --jobs claimed.jsonl
  4. python -m plant.claimed NAME: the four comparisons of SAY in their order, up to the first that is not significant, then everything else as secondary. python -m score.table NAME
     has the causes and the lines THESE RULES TOOK. Whoever checks the claim submits claimed.jsonl again under another name and reads that one the same way.
A job of the list may not be changed: the claim holds the hash of each. Beside every number of the camera stand the two sentences of ASSUMES (score/controllers.py): the top of a side
counter is taken as level where the picture does not show it, and thin objects standing on it are mostly not seen (tops); the ends of the worktop and the place of the draining board
are the known measures of the simulated kitchens (edge).

What the separate check of 26 December 2026 found, and what is left as it is, because a repair would make another candidate (attempts.jsonl has the numbers):
  - Plain delivered and strict FALL against p3d-steps, in the known room and for the camera without errors, because every deliberate touch counts there as a collision, and this
    candidate feels more often. dev150, of 150, candidate / p3d-steps / base. Delivered: known none 80/104/135, firstbuild 78/90/72; camera none 87/94/93, firstbuild 78/77/57. Strict: known none 78/103/134,
    firstbuild 67/77/59; camera none 85/92/92, firstbuild 67/66/41.
  - Runs get longer. Mean end where both sides deliver, p3d-steps to candidate: known none 36.8 to 46.5 s, firstbuild 33.2 to 38.4 s; camera none 36.0 to 42.6 s, firstbuild 33.1 to
    35.4 s. The longest delivered run took 209 s.
  - Load cell, gap 1: a cell that dies or turns noisy during the ordinary +feel descent is taken for the table. The jaws then close above the article and the run goes on (known spoon 4,
    2 of 2). A cell that is stuck or missing there stops the run (2 of 2), and while the hand feels for an edge every fault does (24 of 24).
  - Load cell, gap 2: a cell that dies or sticks in Grip goes unnoticed, and the plate is then pressed with 26 N instead of 9 N (known plate 3, 2 of 2).
Since round 5 there is an option for both gaps, control/cells.py. This candidate does not have it.
"""
import hashlib
import json
import sys

OPTIONS = dict(feel=dict(beside=.015, net=True), centre=True, gentle=True, guard=dict(watch=True))        # the guard only watches: it writes down when it would have stopped
BOTH = dict(roomy=True, wide=dict(near=True), land=1.8)
SIDE = dict(ample=True, edge=True)
PLANNER = dict(known=dict(BOTH, **SIDE), camera=dict(BOTH, **SIDE, cabinet=True, rears=True, tops=True, board=True, mug="either"))
CONDITIONS = ["none", "mid", "firstbuild", "firstbuild-high"]
BEFORE = dict(known=dict(roomy=True, wide=True), camera=dict(roomy=True, wide=True, cabinet=True, rears=True))      # p3d-steps and steps04, as their records have it
SIDES = dict(candidate={c: dict(planner=p, options=OPTIONS) for c, p in PLANNER.items()},
             steps={c: dict(planner=p, options=dict(feel=dict(beside=.015), centre=True)) for c, p in BEFORE.items()}, base={c: {} for c in PLANNER})

# The claim, fixed by the lead on 26 December 2026, before once01 was opened. plant/claimed.py reads a batch by it
SAY = ("Set once01, 150 requests, column delivered with touch, condition firstbuild, two-sided sign test over the 150 pairs of each comparison, level 5 percent, in this fixed order; the first "
       "comparison that is not significant ends the list, and what stands behind it is not claimed: (1) camera, candidate against the base controller without options; (2) known, the same; "
       "(3) camera, candidate against the options of p3d-steps; (4) known, candidate against the options of p3d-steps; everything else (none, mid, firstbuild-high, gentle, delivered, strict, "
       "by room, by task) is reported beside it as secondary and never as the claim.")


def jobs(name, sides=("candidate",), indices=range(150)):
    for index in indices:
        for controller in PLANNER:
            for side in sides:
                yield dict(set=name, index=index, controller=controller, conditions=CONDITIONS, contacts="all", **SIDES[side][controller])


def again(batch="p3h-r4", count=12):
    """Requests of dev150 that run once more on all three sides, to show that the last commit moves nothing. THE RULE, written down before anybody applied it: order the requests by
    sha256("claim-r4|INDEX"); take the first half of ``count`` from those for which the candidate planned to feel for an edge, in either room (``batch`` says which), and the other half
    from the rest, refused ones too. No result goes into it."""
    from simq import store
    edge = {x["params"]["index"] for x in store.results(batch) if (x["record"]["runs"][0]["metrics"].get("edge") or {}).get("on")}
    order = sorted(range(150), key=lambda i: hashlib.sha256(f"claim-r4|{i}".encode()).hexdigest())
    return sorted([i for i in order if i in edge][:count // 2] + [i for i in order if i not in edge][:count - count // 2])


if __name__ == "__main__":
    if sys.argv[1] == "say":
        print(SAY)
    else:
        for job in dict(dev=lambda: jobs("dev150"), claim=lambda: jobs("once01", SIDES), again=lambda: jobs("dev150", sys.argv[2:3], again()))[sys.argv[1]]():
            print(json.dumps(job))
