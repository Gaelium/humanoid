"""Fifth check: runs with a deliberate touch, read by raw.py, and runs on the plain Python stepper, against rows that are there already. Simulated.

    python -m check_fifth.after jobs feel|python > jobs.jsonl     entries check_fifth.raw:many and score.run:one
    python -m check_fifth.after feel BATCH                        against p3b-feel (old rule) and my own reading
    python -m check_fifth.after python BATCH                      against base03
"""
import json
import sys

from .rows import rows, runs

FEEL = [("known", 4), ("camera", 6), ("known", 5), ("known", 10), ("known", 2), ("camera", 18)]
PLAIN = [("known", 74, "firstbuild"), ("known", 149, "firstbuild"), ("camera", 43, "firstbuild"), ("camera", 48, "none"), ("camera", 123, "mid"), ("known", 121, "firstbuild")]


def main(do, *names):
    if do == "jobs" and names[0] == "feel":
        js = [dict(set="dev150", index=i, controller=c, conditions=["none", "tuned", "mid", "firstbuild"], options=dict(feel=True)) for c, i in FEEL]
        return [print(json.dumps(dict(jobs=js[k::3]))) for k in range(3)]
    if do == "jobs":
        return [print(json.dumps(dict(set="dev150", index=i, controller=c, conditions=[n], stepper="python"))) for c, i, n in PLAIN]
    if do == "feel":
        old = runs("p3b-feel")
        for x in rows(names[0]).values():
            if x["status"] != "done":
                print("NO RESULT", x["error"][-500:])
                continue
            for g in x["record"]["read"]:
                k = g["controller"], g["index"], g["condition"]
                o = old.get(k)
                print(*k, g["task"], "| final as in p3b-feel", o and g["final"] == o["hashes"]["final"], "| touch, delivered, strict", [g[c] for c in ("delivered_with_touch", "delivered", "strict")], "there", o and [o[c] for c in ("delivered_with_touch", "delivered", "strict")], g["cause"],
                      "| deliberate", g["his"]["deliberate"], "tip N his", g["his"]["tip_N"], "mine", g["mine"]["tip_N"], "| hits his", [(z["part"], z["thing"], z["peak_N"]) for z in g["his"]["hits"]][:4], "mine", [(*z["pair"], z["peak"]) for z in g["mine"]["hits"]][:4])
        return
    base = runs("base03")
    for x in rows(names[0]).values():
        if x["status"] != "done":
            print("NO RESULT", x["error"][-500:])
            continue
        for r in x["record"]["runs"]:
            o = base[r["controller"], r["request"]["index"], r["condition"]["name"]]
            a, b = r["metrics"], o["metrics"]
            print(r["controller"], r["request"]["index"], r["condition"]["name"], r["stepper"], "| final equal", r["hashes"]["final"] == o["hashes"]["final"], "| hits", len(a["hits"]), "equal", a["hits"] == b["hits"], "| one step only", sum(z["pressed_ms"] == .25 for z in a["hits"]),
                  "| date equal", a["observed"]["accident_s"] == b["observed"]["accident_s"], "| verdicts and cause equal", all(r[c] == o[c] for c in ("delivered_with_touch", "delivered", "strict", "cause", "events", "event_s")), "| s", r["sim_s"], o["sim_s"])


if __name__ == "__main__":
    main(*sys.argv[1:])
