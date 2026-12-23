"""The job lists of this check. Nothing is run here.

    python -m check_fifth_b.lists raw | pinch | numpy > jobs.jsonl

raw     entry check_fifth.raw:many    the 8 queue jobs of chk5-raw again (24 jobs of base02), and 24 more, drawn from the 79 jobs of base02 in which
        two fingers pressed on each other
pinch   entry check_fifth.pinch:fine  chk5-pinch6 again, whose first find was a pair of 10.16 N that the record didn't hold
numpy   entry check_fifth_b.lists:numpy   the same runs by the reader in numpy instead of the compiled one
"""
import json
import sys
from unittest.mock import patch

import numpy as np

from check_fifth.rows import rows, runs

SEED = 562_001


def finger(r):
    """A pair of parts that both belong to the two hands' fingers."""
    return any(z["part"][2:] == "pad" == z["thing"][2:] for z in r["metrics"].get("hits") or ())


def old():
    return [x["params"] for x in rows("chk5-raw").values()]


def more():
    have = {(p["controller"], p["index"]) for x in old() for p in x["jobs"]}
    those = sorted({(z["controller"], z["index"]) for x in rows("pkg2-r6finger").values() for z in x["record"]["grazes"]})
    left = [k for k in those if k not in have]
    print(len(those), "jobs with finger on finger,", len(those) - len(left), "of them in chk5-raw", file=sys.stderr)
    p = {(x["params"]["controller"], x["params"]["index"]): x["params"] for x in rows("base02").values()}
    return [p[left[k]] for k in np.random.default_rng(SEED).permutation(len(left))[:24]]


def numpy(p):
    from score import grazes, run
    out = []
    with patch.object(grazes, "library", lambda: (None, None, "not built")):
        for x in p["jobs"]:
            for r in run.one(x)["runs"]:
                out.append(dict(controller=r["controller"], index=r["request"]["index"], condition=r["condition"]["name"], final=r["hashes"]["final"], stepper=r["stepper"], executed=r["executed"], hits=r["metrics"].get("hits"),
                                **{k: r[k] for k in ("delivered_with_touch", "delivered", "strict", "cause", "events")}, date=(r["metrics"].get("observed") or {}).get("accident_s")))
    return dict(read=out)


if __name__ == "__main__":
    if sys.argv[1] == "raw":
        m = more()
        z = old() + [dict(jobs=m[k::12]) for k in range(12)]
    elif sys.argv[1] == "pinch":
        z = [x["params"] for x in rows("chk5-pinch6").values()]
    else:
        z = [dict(jobs=[dict(set="dev150", index=i, controller=c, conditions=n)]) for c, i, n in (("known", 18, ["mid", "firstbuild"]), ("known", 62, ["mid", "firstbuild"]), ("camera", 48, ["mid", "firstbuild"]))]
    for x in z:
        print(json.dumps(x))
