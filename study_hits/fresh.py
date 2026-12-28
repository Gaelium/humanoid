"""Fresh requests for the switch loft: which they are, by a rule written down before any of them was planned or run. Development only.

THE RULE (28 December 2026). From the public sets homesthree (from index 60 on), homesfour and homesfive, without what plant.unseen.used() names on the day of the draw: the wiping tools
(scrubber, palm brush) in the order of sha256("hits-loft|SET|INDEX"). Each is planned by the camera controller of round 6 (plant/candidate6.py) from its one depth frame, and is kept if that plan
holds the tool with a level hand, because the switch changes nothing else. The first 9 stay in, whatever happens to them. No run and no result goes into it.

THE QUESTION, fixed before the runs too: round 6 with and without loft on these 9, conditions none, mid, firstbuild and firstbuild-high, both from one commit. loft is worth taking over if it
delivers more of them with touch as a first build and not fewer in the other three together.

    python -m study_hits.fresh 9        prints one line per request looked at, and the kept ones last
"""
import hashlib
import json
import sys

import bodies
from fable import g7, kin
from plant import candidate6, unseen
from score import controllers
from score.sets import G7


def order():
    gone, out = unseen.used(), []
    for name in unseen.SETS:
        for r in g7.requests(blocks=[G7.index(name)]):
            if r["task"] in controllers.WIPES and r["index"] >= unseen.FROM.get(name, 0) and r["index"] not in gone[name]:
                out.append((hashlib.sha256(f"hits-loft|{name}|{r['index']}".encode()).hexdigest(), name, r["index"]))
    return [x[1:] for x in sorted(out)]


def level(prog):
    """Does the hand that grips point down less than controllers.LEVEL?"""
    s = next(s for s in prog.segments if s.name == "Grip")
    return kin.forward(prog.arms[s.grip], s.q0["ab".index(s.grip)], (s.base0, 0., 0.))[4] < controllers.LEVEL


if __name__ == "__main__":
    from tests.test_round6 import seen
    kept, want = [], int(sys.argv[1])
    with bodies.using("outboard155"):
        for name, index in order():
            plan = seen(name, index, **candidate6.PLANNER["camera"])
            keep = plan.prog is not None and level(plan.prog)
            print(name, index, plan.refusal or plan.prog.notes["grasp"], "kept" if keep else "", flush=True)
            kept += [f"{name}:{index}"] * keep
            if len(kept) == want:
                break
    print(json.dumps(kept))
