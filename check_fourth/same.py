"""Fourth check of the scorer: 45 random jobs of base02, both controllers, all four conditions, through the committed score.run:one.

    python -m check_fourth.same jobs > jobs.jsonl      entry check_fourth.same:many, three jobs of base02 each
    python -m check_fourth.same compare BATCH [...]    verdict, cause, final state and every kept field against base02
"""
import json
import sys

import numpy as np

SEED = 20261223
ALL = ["none", "tuned", "mid", "firstbuild"]
VERDICT = ("executed", "delivered_with_touch", "delivered", "strict", "cause", "refusal", "events", "event_s", "stepper")
NEW = {"extra", "allowed", "closed", "cut_short"}       # fields that did not exist when base02 ran (rounds 3 and 4)


def fields(r):
    """All measurements, and those of the observer one by one."""
    m = dict(r["metrics"])
    return dict({k: v for k, v in m.items() if k not in NEW and k != "observed"}, **{f"observed.{k}": v for k, v in (m.get("observed") or {}).items()})


def many(p):
    from score import run
    out = [run.one(x) for x in p["jobs"]]
    return dict(runs=[r for x in out for r in x["runs"]], replay=[x["replay"] for x in out])


def picked():
    rng = np.random.default_rng(SEED)
    return [(int(k) // 2, ("known", "camera")[int(k) % 2]) for k in rng.permutation(300)[:45]]


def jobs():
    pick = picked()
    return [dict(jobs=[dict(set="dev150", index=i, controller=who, conditions=ALL) for i, who in pick[k::15]]) for k in range(15)]


def rows(name):
    from simq import store
    return {(r["controller"], r["request"]["index"], r["condition"]["name"]): r for x in store.results(name) if x["status"] == "done" for r in x["record"]["runs"]}


def compare(names):
    new, old = {k: v for n in names for k, v in rows(n).items()}, rows("base02")
    wanted = {(who, i, c) for i, who in picked() for c in ALL}
    print(len(new), "rows,", len(wanted - new.keys()), "wanted rows missing,", len(new.keys() - wanted), "rows not wanted")
    added = set()
    counts = dict(executed=0, final=0, verdict=0, cause=0, everything=0)
    for k, r in sorted(new.items()):
        o = old[k]
        bad = [f for f in VERDICT if r[f] != o[f]]
        a, b = fields(o), fields(r)
        deep = [f"metrics.{m}" for m in sorted(set(a)) if a[m] != b.get(m)]
        added.update(set(b) - set(a))
        deep += [f"hash.{h}" for h in sorted(set(r["hashes"]) | set(o["hashes"])) if r["hashes"].get(h) != o["hashes"].get(h)]
        deep += [f"condition.{h}" for h in r["condition"] if r["condition"][h] != o["condition"].get(h)] + [f"request.{h}" for h in r["request"] if h in o["request"] and r["request"][h] != o["request"][h]]
        counts["executed"] += r["executed"]
        counts["final"] += r["executed"] and r["hashes"]["final"] == o["hashes"]["final"] and r["hashes"]["final"] is not None
        counts["verdict"] += all(r[f] == o[f] for f in ("delivered_with_touch", "delivered", "strict"))
        counts["cause"] += r["cause"] == o["cause"]
        counts["everything"] += not bad and not deep
        if bad or deep:
            print("  DIFFERENT", k, [(f, o[f], r[f]) for f in bad], [(d, a[d[8:]], b.get(d[8:])) if d.startswith("metrics.") and len(str(a[d[8:]])) + len(str(b.get(d[8:]))) < 300 else d for d in deep])
    print(counts, "of", len(new), "; fields that base02 did not have:", sorted(added))
    from collections import Counter
    print("by controller and condition: delivered with touch", dict(sorted(Counter((k[0], k[2]) for k, r in new.items() if r["delivered_with_touch"]).items())))
    print("causes", dict(Counter(r["cause"] for r in new.values())), "steppers", dict(Counter(r["stepper"] for r in new.values() if r["executed"])), "closed", dict(Counter(r["metrics"]["closed"] for r in new.values())))
    print("tasks", dict(Counter(r["request"]["task"] for r in new.values())))


if __name__ == "__main__":
    if sys.argv[1] == "jobs":
        for j in jobs():
            print(json.dumps(j))
    else:
        compare(sys.argv[2:])
