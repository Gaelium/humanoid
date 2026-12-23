"""Fifth check: 40 random jobs of base02, natively through the committed score.run:one, against base03 (and base02) in every field. Simulated runs only.

    python -m check_fifth.same jobs > jobs.jsonl        entry check_fifth.same:many, two jobs of base02 each
    python -m check_fifth.same compare BATCH [...]

Drawn from the 277 jobs that the writer did not repeat himself (his batch pkg2-r5same), before any of them was run here.
"""
from collections import Counter
import json
import sys

import numpy as np

from .rows import flat, rows, runs

SEED, N = 555_001, 40
CLOCK = {"plan_s", "sim_s"}


def many(p):
    from score import run
    out = [run.one(x) for x in p["jobs"]]
    return dict(runs=[r for x in out for r in x["runs"]], replay=[x["replay"] for x in out])


def picked():
    his = {(x["params"]["controller"], x["params"]["index"]) for x in rows("pkg2-r5same").values()}
    all_ = [x["params"] for _, x in sorted(rows("base02").items()) if (x["params"]["controller"], x["params"]["index"]) not in his]
    return [all_[k] for k in np.random.default_rng(SEED).permutation(len(all_))[:N]]


def compare(names):
    got = [(r, x) for n in names for x in rows(n).values() if x["status"] == "done" for r in x["record"]["runs"]]
    bad = [x for n in names for x in rows(n).values() if x["status"] != "done"]
    want = {(p["controller"], p["index"], c) for p in picked() for c in p["conditions"]}
    new = {(r["controller"], r["request"]["index"], r["condition"]["name"]): r for r, _ in got}
    print(len(got), "runs,", len(want ^ new.keys()), "missing or not wanted,", len(bad), "jobs without a result", [x["error"][-300:] for x in bad])
    for name in ("base03", "base02"):
        old, n, places, more = runs(name), Counter(), Counter(), Counter()
        for k, r in sorted(new.items()):
            o = old[k]
            a, b = ({q: v for q, v in flat(z).items() if q not in CLOCK} for z in (r, o))
            d = sorted(q for q in a.keys() | b.keys() if a.get(q, "absent") != b.get(q, "absent"))
            n["runs"] += 1
            n["executed"] += r["executed"]
            n["same final state"] += r["executed"] and r["hashes"]["final"] is not None and r["hashes"]["final"] == o["hashes"]["final"]
            n["same three verdicts"] += all(r[c] == o[c] for c in ("delivered_with_touch", "delivered", "strict"))
            n["same cause"] += r["cause"] == o["cause"]
            n["same events and times"] += r["events"] == o["events"] and r["event_s"] == o["event_s"]
            n["with an accident"] += (r["metrics"].get("observed") or {}).get("accident_s") is not None
            n["same accident date"] += (r["metrics"].get("observed") or {}).get("accident_s") == (o["metrics"].get("observed") or {}).get("accident_s")
            n["with hits"] += bool(r["metrics"].get("hits"))
            n["same hits"] += r["metrics"].get("hits") == o["metrics"].get("hits") or name == "base02"
            n["equal in everything"] += not d
            both = a.keys() & b.keys()
            places.update(q for q in d if q in both)
            more.update(".".join(q.split(".")[:2]) for q in d if q not in both)
            if name == "base03" and any(q in both for q in d):
                print("  DIFFERENT", k, [(q, a[q], b[q]) for q in d if q in both][:6])
        print(f"against {name}:", dict(n), "| both have, not equal:", dict(places), "| only one has:", dict(more))
    print("by controller and condition: [runs, with touch, delivered, strict]", {c: [sum(k[0::2] == c for k in new)] + [sum(r[f] for k, r in new.items() if k[0::2] == c) for f in ("delivered_with_touch", "delivered", "strict")] for c in sorted({k[0::2] for k in new})})
    print("causes", dict(Counter(r["cause"] for r in new.values())), "| steppers", dict(Counter(r["stepper"] for r in new.values() if r["executed"])), "| tasks", dict(Counter(r["request"]["task"] for r in new.values())))
    print("hits None:", sum(r["executed"] and r["metrics"].get("hits") is None for r in new.values()))
    was = runs("base02")
    print("runs among them whose date moved from base02:", sum(r["executed"] and r["metrics"]["observed"]["accident_s"] != was[k]["metrics"]["observed"]["accident_s"] for k, r in new.items()))


if __name__ == "__main__":
    if sys.argv[1] == "jobs":
        pick = picked()
        for k in range(20):
            print(json.dumps(dict(jobs=pick[k::20])))
    else:
        compare(sys.argv[2:])
