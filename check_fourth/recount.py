"""Fourth check: my own count over the writer's batch pkg2-r4graze, and the three rules that he puts before the lead. No simulation.

    python -m check_fourth.recount
"""
from collections import Counter

from simq import store

base = {(r["controller"], r["request"]["index"], r["condition"]["name"]): r for x in store.results("base02") for r in x["record"]["runs"]}
rows = {(r["controller"], r["index"], r["condition"]): r for x in store.results("pkg2-r4graze") if x["status"] == "done" for r in x["record"]["grazes"]}
good = {k for k, r in rows.items() if r["delivered_with_touch"]}
print("base02:", len(base), "rows,", sum(r["executed"] for r in base.values()), "executed,", sum(r["delivered_with_touch"] for r in base.values()), "delivered with touch,", sum(r["delivered"] for r in base.values()), "delivered,",
      sum(r["strict"] for r in base.values()), "strict; known firstbuild", sum(r["delivered_with_touch"] for k, r in base.items() if k[0] == "known" and k[2] == "firstbuild"))
print("writer's batch:", len(rows), "runs, same final state in", sum(r["final"] == base[k]["hashes"]["final"] for k, r in rows.items()), ", steppers", dict(Counter(r["stepper"] for r in rows.values())), ", delivered", len(good))
for kind in ("room", "tip", "article", "robot"):
    left = {k: [z for z in r["kept"] if z["kind"] == kind and not z["counted"]] for k, r in rows.items()}
    some = {k for k, z in left.items() if z}
    print(f"{kind:8s} uncounted in {len(some)} runs, above 10 / 50 / 100 N in {[sum(any(z['peak_N'] > n for z in left[k]) for k in some) for n in (10, 50, 100)]}; delivered {sorted(some & good)}; known {sum(k[0] == 'known' for k in some)}, camera {sum(k[0] == 'camera' for k in some)}; "
          f"without a collision event {sorted(k for k in some if 'collision' not in base[k]['events'])[:9]}; parts {dict(Counter(z['part'].lstrip('ab') if z['part'][:1] in 'ab' else z['part'] for k in some for z in left[k]).most_common(6))}")
tip = {k for k, r in rows.items() if any(z["kind"] == "tip" for z in r["kept"])}
print("any fingertip on the table, counted or not:", len(tip), "runs,", len(tip & good), "delivered; with a collision event", sum("collision" in base[k]["events"] for k in tip))
over = [k for k, r in rows.items() if any(n > 40 for n in r["number"].values())]
print("more than 40 of a kind:", len(over), over)
# rule B: everything but a fingertip on the table that meets something forbidden above 10 N counts, however short
hit = {k: min((z["start"] for z in r["kept"] if z["kind"] != "tip" and z["peak_N"] > 10.), default=None) for k, r in rows.items()}
new = {k for k, t in hit.items() if t is not None and "collision" not in base[k]["events"]}
print("rule B: runs that get a first collision", sorted(new), "of them delivered", sorted(new & good), "strict", sum(base[k]["strict"] for k in new))
early = {k: (hit[k], base[k]["metrics"]["observed"]["accident_s"]) for k in rows if hit[k] is not None and base[k]["metrics"]["observed"]["accident_s"] is not None and hit[k] < base[k]["metrics"]["observed"]["accident_s"] - 1e-3}
print("rule B: accident dated earlier in", len(early), "runs; by more than 0.02 s in", sum(b - a > .02 for a, b in early.values()))
for k in (("known", 55, "firstbuild"), ("known", 149, "firstbuild"), ("known", 74, "firstbuild")):
    print(k, base[k]["events"], base[k]["event_s"], [z for z in rows[k]["kept"] if z["kind"] != "tip"][:6])
print("\nearlier by rule B:")
for k, (a, b) in sorted(early.items()):
    z = next(z for z in rows[k]["kept"] if z["start"] == a and z["kind"] != "tip")
    print(" ", k, f"{b} -> {a}", z["kind"], z["part"], z["thing"], z["peak_N"], "N, counted" if z["counted"] else "N, NOT counted", z["looks"], "looks", z["phase"], base[k]["cause"])
weak = [(k, z) for k, r in rows.items() for z in r["kept"] if z["kind"] == "room" and not z["counted"] and z["peak_N"] <= 10. and not any(y["peak_N"] > 10. and y["kind"] == "room" and not y["counted"] for y in r["kept"])]
print("only weak ones:", weak)

# what the rules would change, through the committed score/verdict.py
import copy
from score import verdict


def again(k, t):
    r = copy.deepcopy(base[k])
    if "collision" not in r["events"]:
        r["events"].append("collision")
    r["event_s"]["collision"] = min(t, r["event_s"].get("collision", t))
    seen = r["metrics"]["observed"]
    seen["accident_s"] = t if seen["accident_s"] is None else min(t, seen["accident_s"])
    return r, verdict.judge(copy.deepcopy(r))


def rule(name, when):
    was, now, dated, cause = 0, 0, 0, []
    for k, t in when.items():
        if t is None:
            continue
        o = base[k]["metrics"]["observed"]["accident_s"]
        dated += o is not None and t < o - 1e-3
        r, z = again(k, t)
        was, now = was + base[k]["delivered_with_touch"], now + z["delivered_with_touch"]
        if z["cause"] != base[k]["cause"]:
            cause.append((k, base[k]["cause"], z["cause"]))
    strict = sum(base[k]["strict"] for k, t in when.items() if t is not None)
    print(f"\n{name}: {was - now} of {len(good)} delivered lost, {strict} of {sum(r['strict'] for r in base.values())} strict lost; accident dated earlier in {dated} runs; cause changes {cause}")


first = lambda r, test: min((z["start"] for z in r["kept"] if z["kind"] != "tip" and test(z)), default=None)
rule("B, above 10 N however short, dated from the first contact", {k: first(r, lambda z: z["peak_N"] > 10.) for k, r in rows.items()})
rule("B, only for grazes that the present rule never counts", {k: first(r, lambda z: z["peak_N"] > 10. and not z["counted"]) for k, r in rows.items()})
rule("C, 20 ms of pressing in total with pauses under 20 ms", {k: first(r, lambda z: z["pressed_ms"] >= 20.) for k, r in rows.items()})
for n in (1., 5., 20., 50., 100., 300.):
    rule(f"B with {n:.0f} N", {k: first(r, lambda z: z["peak_N"] > n) for k, r in rows.items()})
