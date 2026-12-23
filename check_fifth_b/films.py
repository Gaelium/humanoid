"""Real contacts for the film's words: what film.proof:contacts finds when it repeats a run of base03 in the commit that base03 names.

    python -m check_fifth_b.films jobs > jobs.jsonl       entry film.proof:contacts
    python -m check_fifth_b.films show BATCH
"""
import copy
import json
import sys

RUNS = [("known", 74, "firstbuild"), ("known", 149, "firstbuild"), ("camera", 43, "firstbuild"), ("known", 62, "firstbuild"), ("camera", 76, "none")]


def show(batch):
    from film import proof, words
    from score import verdict
    from check_fifth.rows import rows
    for x in rows(batch).values():
        if x["status"] != "done":
            print("NO RESULT", x["error"][-600:])
            continue
        z, r = x["record"], x["params"]["record"]
        run = proof.Run(r, z)
        t = run.take("base03", "0" * 40)
        s = words.said(t, words.moments(t), dict(count=[1, 2]))
        print(z["ref"]["controller"], z["ref"]["index"], z["ref"]["condition"], "| commit", z["commit"][:7], "| differs from the record in", z["differs"], "of", z["compared"], "| verdict", r["delivered_with_touch"], r["delivered"], r["cause"], r["events"], "accident", r["metrics"]["observed"]["accident_s"])
        print("   first hits", [(h["part"], h["thing"], h["start"], h["peak_N"]) for h in r["metrics"]["hits"][:3]], "hardest", max((h["peak_N"] for h in r["metrics"]["hits"]), default=None))
        for m in s["moments"]:
            print("   ", round(m["t"], 4), m["text"], "|", m["short"], "| counts", m["counts"], "| ring", bool(m["at"]))
        print("    REASON", s["reason"], "| CAUSE", s["cause"], "| SHORT", s["short"])
        print("    PROOF, not right:", [q for q in proof.sentences(run, t, dict(count=[1, 2]), words) if not q[2]])
        # the same run as if its first contact had fallen between two looks and the camera had missed the part
        if verdict.hard_hits(r):
            y = copy.deepcopy(r)
            y["metrics"].update(interference=None, unseen=[verdict.hard_hits(r)[0]["thing"]], pose=dict(meets=True))
            y = verdict.judge(y)
            t = proof.Run(y, z).take("base03", "0" * 40)
            s = words.said(t, words.moments(t), dict(count=[1, 2]))
            print("    MADE UP, unseen and no first contact:", y["cause"], "|", [m["text"] for m in s["moments"]], "|", s["cause"], "|", s["reason"])


if __name__ == "__main__":
    if sys.argv[1] == "jobs":
        from film import shoot
        for c, i, n in RUNS:
            print(json.dumps({k: v for k, v in shoot.order(dict(batch="base03", controller=c, index=i, condition=n)).items() if k != "out"}))
    else:
        show(sys.argv[2])
