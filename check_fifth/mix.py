"""Fifth check: does a comparison ever judge its two sides by different rules? No simulation. Own counts from the raw records beside the committed tools.

    python -m check_fifth.mix
"""
import contextlib
import copy
import io
import json
import os
from pathlib import Path
import sys
import tempfile

import numpy as np

from .rows import HOME, rows, runs

D = Path(tempfile.mkdtemp(dir=os.environ["CHECK_TMP"]))
MAIN = ("none", "tuned", "mid", "firstbuild")


def written(name, keep=lambda x: True, change=lambda r: r):
    """A file of result lines made from base03."""
    path = D / f"{name}.jsonl"
    with open(path, "w") as f:
        for x in rows("base03").values():
            if keep(x["params"]):
                x = copy.deepcopy(x)
                x["record"]["runs"] = [change(r) for r in x["record"]["runs"]]
                f.write(json.dumps(dict(x, batch=name)) + "\n")
    return str(path)


def blind(*which):
    """These runs hold no list, with the verdict of base02, as a scan that missed them would leave them."""
    old = runs("base02")

    def change(r):
        k = r["controller"], r["request"]["index"], r["condition"]["name"]
        return copy.deepcopy(old[k]) if not which or k in which else r
    return change


def call(f, *a):
    out = io.StringIO()
    try:
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
            f(*a)
    except SystemExit as e:
        out.write(f"EXIT {e}")
    return out.getvalue()


def main():
    from score import compare, table
    new, old = runs("base03"), runs("base02")
    count = lambda z, c, n: sum(r["delivered_with_touch"] for k, r in z.items() if k[0] == c and k[2] == n)
    known, camera = (written(c, lambda p, c=c: p["controller"] == c) for c in ("known", "camera"))
    known_old = written("known_old", lambda p: p["controller"] == "known", blind())
    one_lost = written("known_one_lost", lambda p: p["controller"] == "known", blind(("known", 11, "tuned")))
    one_dead = written("camera_one_lost", lambda p: p["controller"] == "camera", blind(("camera", 11, "none")))
    print("new rule known firstbuild", count(new, "known", "firstbuild"), "old", count(old, "known", "firstbuild"))
    lines = lambda t: "\n".join("   " + x[:250] for x in t.splitlines() if any(w in x for w in ("HARD", "hits above", "named beforehand", "NOT POOLED", "all 4", "EXIT", "CUT", "whole requests")))
    for title, args in (("both know", [known, camera]), ("first is old", [known_old, camera]), ("second is old", [camera, known_old]), ("one run of 600 lost, not in the condition that is named", [one_lost, camera]),
                        ("the same, the loss on the other side", [known, one_dead]), ("--also with an old batch", [known, camera, "--also", known, known_old]),
                        ("only familiar rooms, the lost run", [one_lost, camera, "--rooms", "familiar"]), ("only unfamiliar rooms, the lost run", [one_lost, camera, "--rooms", "unfamiliar"]), ("queue names base02 and base03", ["base02", "base03"])):
        for c in ("firstbuild", "mid"):
            print(f"{title}, {c}\n{lines(call(compare.main, [*args, '--condition', c]))}")
    print("request 11 is in a", "familiar" if new["known", 11, "tuned"]["request"]["familiar"] else "unfamiliar", "room")
    for title, names in (("base03", ["base03"]), ("known new, camera old in part", [known, one_dead]), ("base02", ["base02"])):
        with contextlib.redirect_stdout(io.StringIO()) as out:
            sys.argv = ["table", *names]
            table.main()
        t = out.getvalue().splitlines()
        print(title, "\n" + "\n".join("   " + x[:260] for x in t if "HARD HITS" in x or x.split()[:3] in (["known", "firstbuild", "all"], ["known", "firstbuild", "unfamiliar"])))
    # the tools of package 6 read the verdicts themselves
    from bodies import trial
    from bodies.table import runs as read
    other = [dict(copy.deepcopy(r), body="aharobot") for r in read(map(json.dumps, rows("base02").values()))]
    ours = list(read(map(json.dumps, rows("base03").values())))
    z = trial.paired(ours, other)["aharobot", "known", "firstbuild", "unfamiliar"]
    print("bodies.trial paired, the same runs once by the old and once by the new rule, known firstbuild unfamiliar:", z, "(a difference here is the mixing alone)")
    # random losses: the two sides must agree with my own count under one rule
    rng, wrong, tried = np.random.default_rng(7), 0, 0
    from score.compare import pair
    group = lambda z, c: {("dev150", k): {n: copy.deepcopy(z[c, k, n]) for n in MAIN} for k in range(150)}
    A, B, OA, OB = group(new, "known"), group(new, "camera"), group(old, "known"), group(old, "camera")
    for _ in range(300):
        a, b = ({k: dict(v) for k, v in z.items()} for z in (A, B))
        lost = []
        for side, z, was in ((0, a, OA), (1, b, OB)):
            for _ in range(int(rng.integers(0, 3)) if rng.random() < .6 else 0):
                k, n = ("dev150", int(rng.integers(150))), MAIN[rng.integers(4)]
                z[k][n] = was[k][n]
                lost += [(k, n)] * bool(was[k][n]["executed"])
        rooms, c = ("all", "familiar", "unfamiliar")[rng.integers(3)], MAIN[rng.integers(4)]
        keys = [k for k in A if rooms == "all" or (rooms == "familiar") == A[k][c]["request"]["familiar"]]
        before = any(k in keys for k, n in lost)
        X, Y = (OA, OB) if before else (A, B)
        z = pair(a, b, c, rooms)
        tried += 1
        ok = (z["a"], z["b"], z["n"]) == (sum(X[k][c]["delivered_with_touch"] for k in keys), sum(Y[k][c]["delivered_with_touch"] for k in keys), len(keys)) and (z["rule"] != "hard hits count") == before
        ok &= z["pooled_change"] == sum(Y[k][n]["delivered_with_touch"] - X[k][n]["delivered_with_touch"] for k in keys for n in MAIN)
        wrong += not ok
        if not ok:
            print("  WRONG", rooms, c, lost, z["rule"], z["a"], z["b"])
    print("random losses:", tried - wrong, "of", tried, "comparisons judged both sides by the one rule that I expect")


if __name__ == "__main__":
    main()
