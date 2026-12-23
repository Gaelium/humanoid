"""Fourth check: does score.table compare use exactly the same requests on both sides when the batches have different lengths?

    python -m check_fourth.cut          rows of base02 written to files of my own, cut, shuffled and spoiled at random; no simulation
"""
import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np
from scipy.stats import binomtest

from score import compare, conditions
from simq import store

FAIL = "I broke this job"


def main():
    rng, lines = np.random.default_rng(99), store.results("base02")
    by = {(x["params"]["controller"], x["params"]["index"]): x for x in lines}
    d = Path(tempfile.mkdtemp())
    good = 0
    for trial in range(120):
        na, nb = rng.integers(5, 151, 2)
        ia, ib = (sorted(rng.choice(150, n, replace=False).tolist()) for n in (na, nb))
        common = sorted(set(ia) & set(ib))
        out, truth = [], []
        for tag, idx, who in (("a", ia, "known"), ("b", ib, "camera")):
            rows, won = [], {}
            broken = set(rng.choice(idx, min(3, len(idx)), replace=False).tolist()) if trial % 3 == 0 else set()
            for i in idx:
                x = copy.deepcopy(by[who, i])
                x["batch"], x["job"] = tag, 1000 + i
                if i in broken:
                    x = {k: v for k, v in x.items() if k != "record"}
                    x.update(status="error", error=FAIL)
                rows.append(x)
                for c in conditions.MAIN:
                    won[i, c] = False if i in broken else next(r["delivered_with_touch"] for r in x["record"]["runs"] if r["condition"]["name"] == c)
            rng.shuffle(rows)
            f = d / f"{trial}{tag}.jsonl"
            f.write_text("\n".join(map(json.dumps, rows)) + "\n")
            out.append(str(f))
            truth.append(won)
        condition = conditions.MAIN[trial % 4]
        rooms = ("all", "familiar", "unfamiliar")[trial % 3]
        fam = {i: by["known", i]["record"]["runs"][0]["request"]["familiar"] for i in range(150)}
        use = [i for i in common if rooms == "all" or fam[i] == (rooms == "familiar")]
        if not use:
            print("trial", trial, "nothing in common in", rooms, len(common))
            continue
        z = compare.pair(*(compare.runs_of(f) for f in out), condition, rooms)
        a, b = truth
        gained, lost = [i for i in use if b[i, condition] and not a[i, condition]], [i for i in use if a[i, condition] and not b[i, condition]]
        k = len(gained) + len(lost)
        mine = dict(had=[len(ia), len(ib)], both=len(common), n=len(use), a=sum(a[i, condition] for i in use), b=sum(b[i, condition] for i in use), gained=gained, lost=lost,
                    pooled_runs=4 * len(use), pooled_change=sum(b[i, c] - a[i, c] for i in use for c in conditions.MAIN))
        p = binomtest(len(gained), k, .5).pvalue if k else 1.
        wrong = {q: (z[q], v) for q, v in mine.items() if z[q] != v}
        if abs(p - z["p"]) > 1e-9:
            wrong["p"] = z["p"], p
        good += not wrong
        if wrong:
            print("trial", trial, "WRONG", wrong)
    print(f"{good} of 120 random pairs of batches: the same requests on both sides, counts, gains, losses and McNemar p equal to my own")

    # through the command, as people use it
    def write(name, who, idx, change=lambda x: x):
        f = d / name
        f.write_text("\n".join(json.dumps(change(copy.deepcopy(by[who, i]))) for i in idx) + "\n")
        return str(f)

    def ask(*argv):
        r = subprocess.run([sys.executable, "-m", "score.table", "compare", *argv], capture_output=True, text=True)
        return f"exit {r.returncode}\n" + (r.stdout + r.stderr)[:1500]

    def fewer(x):
        if x["params"]["index"] == 3:
            x["record"]["runs"] = [r for r in x["record"]["runs"] if r["condition"]["name"] != "mid"]
        return x

    def none(x):
        x["record"]["runs"] = [r for r in x["record"]["runs"] if r["condition"]["name"] != "firstbuild"] if x["params"]["index"] == 3 else x["record"]["runs"]
        return x
    long, short = write("long", "known", range(150)), write("short", "camera", range(60))
    print("\n--- 150 against 60\n" + ask(long, short))
    print("\n--- 60 against 150\n" + ask(short, long))
    print("\n--- nothing in common\n" + ask(write("low", "known", range(20)), write("high", "camera", range(40, 75))))
    print("\n--- one request of the shorter one lacks mid\n" + ask(long, write("lacks", "camera", range(60), fewer)))
    print("\n--- one request of the shorter one lacks firstbuild\n" + ask(long, write("lacks2", "camera", range(60), none)))
    print("\n--- one task only\n" + ask(write("cups", "known", range(0, 150, 15)), short))


if __name__ == "__main__":
    main()
