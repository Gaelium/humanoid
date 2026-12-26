"""Job lists of round 5: the hand of package 5 on the home robot, and load cells that break. Each list says which decision it serves. It writes text and runs nothing.

    python -m plant.printed LIST > jobs.jsonl          one of LISTS below. The entry of each list stands beside it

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


def swaps():
    """DECIDES whether the program waits long enough for the printed hand at the first and at the second grip. Run once before the change and once after it. wrist.loads"""
    for index in SWAPS:
        for controller, side in SIDES["candidate"].items():
            yield dict(FLAT, index=index, controller=controller, hand="cad_pair", conditions=CONDITIONS, **side)


LISTS = dict(swaps=("hardware.hand.wrist:loads", swaps))

if __name__ == "__main__":
    for job in LISTS[sys.argv[1]][1]():
        print(json.dumps(job))
