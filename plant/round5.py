"""Job lists of round 5: the hand of package 5 on the home robot, and load cells that break. Each list says which decision it serves. It writes text and runs nothing.

    python -m plant.round5 LIST > jobs.jsonl          one of LISTS below. The entry of each list stands beside it

The printed hand is cad_pair, slim on the left arm and broad on the right, on the body outboard155_flat: packages 5 and 6 treat that body as the one of this hand (hardware/hand/reach.py,
PAIR; every wrist load of hardware/hand/wrist.py). The other side of a comparison is the common hand, broad, on the same body with the same options, so that only the hand differs.
All options are those of plant/candidate.py, taken from there.
"""
import json
import sys

from .candidate import CONDITIONS, SIDES

FLAT = dict(body="outboard155_flat", set="dev150")
HANDS = "cad_pair", "broad"
SWAPS = 10, 40, 100, 145        # the hand-overs of dev150 that the printed hand lost with the program as it was before round 5


def swaps(controllers=("known", "camera")):
    """DECIDES whether the program waits long enough for the printed hand at the first and at the second grip. Run once before the change and once after it. The camera twice, because an
    argument was missing in bodies/trial.py the first time. wrist.loads"""
    for index in SWAPS:
        for controller, side in SIDES["candidate"].items():
            if controller not in controllers:
                continue
            yield dict(FLAT, index=index, controller=controller, hand="cad_pair", conditions=CONDITIONS, **side)


KEPT = dict(known=(20, 17, 19, 61, 18, 25, 26), camera=(20, 62, 88, 69, 87, 15, 64, 21, 70))


def kept():
    """DECIDES the limits of the rules for load cells (control/cells.py), from the readings alone, before any run with them: what healthy cells show in the candidate of round 4, whose
    slow set-down and search for edges no kept run has. Block, bowl, spoon, mug, plate, handoff, bin; block, bowl, rack, shelf, sink, cup, spoon, scrubber, handoff. None of them is
    among the 30 on which the rules are counted. guard.one"""
    for controller, side in SIDES["candidate"].items():
        for index in KEPT[controller]:
            yield dict(set="dev150", index=index, controller=controller, conditions=["none", "firstbuild", "rough"], **side)


BREAKS = dict(known=(4, 3, 20, 25, 26), camera=(46, 87, 32, 96))
CELLS = {c: dict(side, options=dict(side["options"], cells=True)) for c, side in SIDES["candidate"].items()}


def breaks(side):
    """DECIDES whether a broken cell can still make the hand press blindly. Spoon, plate, block, handoff, bin; mug, sink, bowl, scrubber: one request each, among them the two on which
    the gaps were found (known 4 and 3). Four kinds of fault, once in every phase of the program. breaks0 without the option cells, breaks1 with it. faults.phases"""
    for controller, more in side.items():
        for index in BREAKS[controller]:
            for kinds in ("dead", "gone"), ("stuck", "noisy"):
                yield dict(set="dev150", index=index, controller=controller, conditions=["firstbuild"], study=True, kinds=kinds, **more)


def late():
    """DECIDES the same for the sink, whose two jobs of the second breaks1 list ran into the limit of 3600 s: one kind of fault per job. faults.phases"""
    for kind in "dead", "gone", "stuck", "noisy":
        yield dict(set="dev150", index=87, controller="camera", conditions=["firstbuild"], study=True, kinds=[kind], **CELLS["camera"])


def sound():
    """DECIDES whether the option cells may ever join a candidate: how many good runs it stops, with 0 as the goal. The four conditions of p3h-r4 on 30 requests, two of each task, that
    gave no reading to set the limits by, except 58. The other side is p3h-r4 itself: every run that does not stop has to end in the same state to the last bit. guard.one"""
    for controller, more in CELLS.items():
        for index in range(30, 60):
            yield dict(set="dev150", index=index, controller=controller, conditions=CONDITIONS, **more)


def score():
    """DECIDES whether the printed hand may take the place of the common hand in the score. The first 60 requests of dev150, both controllers, none and firstbuild. wrist.loads, for both
    hands, so that only the hand differs"""
    for hand in HANDS:
        for controller, more in SIDES["candidate"].items():
            for index in range(60):
                yield dict(FLAT, index=index, controller=controller, hand=hand, conditions=["none", "firstbuild"], **more)


def fresh():
    """DECIDES whether the repaired rule for what is left of a touch also leaves requests alone that had no part in it: the list sound stopped 5 of 214 good runs, and the repair was made
    on those readings. For each controller the first request from 60 on, not in KEPT, that feels for edges and is delivered in all four conditions of p3h-r4. Only two, because the
    420 jobs of round 5 end here. guard.one"""
    for controller, index in (("known", 75), ("camera", 99)):
        yield dict(set="dev150", index=index, controller=controller, conditions=CONDITIONS, **CELLS[controller])


AGAIN = [90 + k + 15 * (k % 2) for k in range(15)]      # each task once, in familiar and in unfamiliar rooms by turns, and none of them in the list sound


def again():
    """DECIDES whether the candidate of the claim still runs to the last bit as in p3h-r4 (hashes.final) with everything of round 5 switched off. 15 requests: 5 with both controllers, 5 with
    each one alone. score.run:one"""
    for controller, more in SIDES["candidate"].items():
        for index in AGAIN[:5] + (AGAIN[5:10] if controller == "known" else AGAIN[10:]):
            yield dict(set="dev150", index=index, controller=controller, conditions=CONDITIONS, contacts="all", **more)


def score2():
    """DECIDES the same after the hand has learned to open as wide as it is asked (hardware/hand/mjcf.py, Opening): 10 of the 19 runs that the printed hand lost in the list score were
    touches that the scorer refused, because the hand stood 2.0 to 2.3 mm narrower than planned. The printed hand alone, 120 jobs. The common hand is unchanged, its rows are those of
    p3i-score. NOT RUN in round 5: the 420 jobs of that order were used up. wrist.loads"""
    yield from (p for p in score() if p["hand"] == HANDS[0])


LISTS = dict(swaps=("hardware.hand.wrist:loads", swaps), swapsc=("hardware.hand.wrist:loads", lambda: swaps(("camera",))), kept=("plant.guard:one", kept), breaks0=("plant.faults:phases", lambda: breaks(SIDES["candidate"])),
             breaks1=("plant.faults:phases", lambda: breaks(CELLS)), sound=("plant.guard:one", sound), score=("hardware.hand.wrist:loads", score),
             late=("plant.faults:phases", late), fresh=("plant.guard:one", fresh), score2=("hardware.hand.wrist:loads", score2), again=("score.run:one", again))

if __name__ == "__main__":
    for job in LISTS[sys.argv[1]][1]():
        print(json.dumps(job))
