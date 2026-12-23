"""The numpy reader against base03, run by run.  python -m check_fifth_b.numpy_b BATCH"""
import sys

from check_fifth.rows import rows, runs

new, n = runs("base03"), 0
for x in rows(sys.argv[1]).values():
    for z in x["record"]["read"]:
        r = new[z["controller"], z["index"], z["condition"]]
        pick = lambda hs: [{k: v for k, v in h.items() if k != "Ns"} for h in hs or []]
        off = [(a, b) for a, b in zip(pick(z["hits"]), pick(r["metrics"]["hits"])) if a != b]
        print(z["controller"], z["index"], z["condition"], z["stepper"], "final", z["final"] == r["hashes"]["final"], "verdicts", all(z[k] == r[k] for k in ("delivered_with_touch", "delivered", "strict", "cause", "events")), "date", z["date"] == r["metrics"]["observed"]["accident_s"],
              "hits", len(z["hits"]), len(r["metrics"]["hits"]), "finger", sum(h["part"][2:] == "pad" == h["thing"][2:] for h in z["hits"]), "equal", not off and len(z["hits"]) == len(r["metrics"]["hits"]), off[:2])
