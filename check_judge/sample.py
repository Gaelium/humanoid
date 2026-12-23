"""Draws the runs of base02 that check_judge/judge.py looks at, and writes one queue job per run.

    python check_judge/sample.py RESULTS.jsonl OUT_FOLDER > jobs.jsonl

SEED was written here and committed before the first draw. Three draws, in this order, from the runs in which the robot moved:
  yes    100 of the runs called delivered with touch, each with the same chance
  no     100 of the runs not called so, each with the same chance. A refused request has no motion; those are looked at apart
  more   for every task, controller and verdict that has runs but none above: one run. These only widen the look at the tasks
         and stay out of the error rates
"""
import json
import sys

import numpy as np

SEED = 5180264
N = 100


def draw(path):
    rows = [r for x in open(path) if x.strip() for r in json.loads(x)["record"]["runs"]]
    rows = sorted((r for r in rows if r["executed"]), key=lambda r: (r["controller"], r["request"]["index"], ["none", "tuned", "mid", "firstbuild"].index(r["condition"]["name"])))
    rng, out = np.random.default_rng(SEED), []
    halves = {part: [r for r in rows if r["delivered_with_touch"] == yes] for part, yes in (("yes", True), ("no", False))}
    for part, rs in halves.items():
        out += [(part, rs[i]) for i in sorted(rng.choice(len(rs), N, replace=False))]
    group = lambda r: (r["request"]["task"], r["controller"], r["delivered_with_touch"])
    have = {group(r) for _, r in out}
    for g in sorted({group(r) for r in rows} - have):
        rs = [r for r in rows if group(r) == g]
        out.append(("more", rs[rng.integers(len(rs))]))
    return out, {k: len(v) for k, v in halves.items()}


if __name__ == "__main__":
    picks, sizes = draw(sys.argv[1])
    print({**sizes, "picked": len(picks)}, file=sys.stderr)
    for part, r in picks:
        print(json.dumps(dict(part=part, controller=r["controller"], index=r["request"]["index"], condition=r["condition"]["name"], out=sys.argv[2], final=r["hashes"]["final"])))
