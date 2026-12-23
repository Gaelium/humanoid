"""Own judge against the record, run by run, and what the sample says about all 1200 runs of base02. Simulated.

    python check_judge/compare.py RESULTS.jsonl SAMPLE_JOBS.jsonl JUDGED.jsonl
"""
from collections import Counter
import json
import sys

import numpy as np
from scipy.stats import hypergeom


def limits(x, n, N, alpha=.05):
    """Exact limits for the number of wrong runs among N, when x of n drawn without replacement are wrong."""
    ks = np.arange(x, N - (n - x) + 1)
    low = ks[hypergeom.sf(x - 1, N, ks, n) > alpha / 2] if x else ks[:1]
    high = ks[hypergeom.cdf(x, N, ks, n) > alpha / 2]
    return int(low.min()), int(high.max())


def main():
    rows = {(r["controller"], r["request"]["index"], r["condition"]["name"]): r for x in open(sys.argv[1]) if x.strip() for r in json.loads(x)["record"]["runs"]}
    part = {(j["controller"], j["index"], j["condition"]): j["part"] for j in map(json.loads, open(sys.argv[2]))}
    judged = {(j["controller"], j["index"], j["condition"]): j for j in map(json.loads, open(sys.argv[3]))}
    print("drawn", len(part), dict(Counter(part.values())), "judged", len(judged), "missing", len(set(part) - set(judged)))
    sizes = Counter(r["delivered_with_touch"] for r in rows.values() if r["executed"])
    table, wrong = Counter(), Counter()
    for k, j in judged.items():
        r = rows[k]
        table[part[k], "record " + ("yes" if r["delivered_with_touch"] else "no"), "judge " + ("yes" if j["ok"] else "no")] += 1
        wrong[part[k]] += j["ok"] != r["delivered_with_touch"]
    for k, v in sorted(table.items()):
        print(" ", *k, v)
    print("tasks", len({j["task"] for j in judged.values()}), dict(Counter((j["task"], j["controller"]) for j in judged.values())))
    print("conditions", dict(Counter(j["condition"] for j in judged.values())), "rooms", dict(Counter(rows[k]["request"]["familiar"] for k in judged)))
    for k, j in sorted(judged.items()):
        r = rows[k]
        if j["ok"] != r["delivered_with_touch"]:
            print("DIFFER", part[k], k, j["task"], "judge", j["ok"], j["why"], "record", r["delivered_with_touch"], r["events"], r["cause"], r["metrics"].get("interference"), j["hits"][:2])
    lo = hi = est = 0
    for name, yes in (("yes", True), ("no", False)):
        n, N = sum(v == name for v in part.values()), sizes[yes]
        a, b = limits(wrong[name], n, N, .025)
        est, lo, hi = est + N * wrong[name] / n, lo + a, hi + b
        print(f"called {name}: {wrong[name]} of {n} wrong, population {N}: {limits(wrong[name], n, N)} wrong runs at 95%")
    print(f"all {sum(sizes.values())} moving runs of 1200: about {est:.1f} wrong, {lo} to {hi} at 95% (both halves together); of 1200: {100 * est / 1200:.2f}% [{100 * lo / 1200:.2f}, {100 * hi / 1200:.2f}]")
    print("same numbers as the scorer: greatest difference in end position",
          max((abs(j["off_mm"] - rows[k]["metrics"]["end_mm"]) for k, j in judged.items() if "off_mm" in j), default=None), "mm; in opening",
          max((abs(j["open"] - rows[k]["metrics"]["open_result"]) for k, j in judged.items() if "open" in j), default=None))
    print("greatest gap between my goal and the scorer's", max((j["scorer_goal_gap_mm"] for j in judged.values() if "off_mm" in j), default=None), "mm")
    # what an owner might not accept, among the runs that the record calls delivered
    yes = {k: j for k, j in judged.items() if rows[k]["delivered_with_touch"]}
    print("\nOWNER'S LOOK at", len(yes), "runs called delivered,", sum("off_mm" in j for j in yes.values()), "with a free article")
    tests = dict(
        upside_down=lambda j: j.get("tilt", 0) > 90, leaning=lambda j: j.get("tilt", 0) > 3, tipped_on_the_way=lambda j: j.get("tilt_most", 0) > 30,
        over_the_edge=lambda j: j.get("foot_inside_mm") is not None and j["foot_inside_mm"] < 0, weight_not_over_support=lambda j: j.get("com_inside_mm") is not None and j["com_inside_mm"] < 0,
        still_touched=lambda j: j["held_at_end"], half_way_on_the_table=lambda j: j["task"] not in ("scrubber", "palmbrush") and j.get("way_in_air", 1) < .8,
        shoved_over_10mm_while_gripping=lambda j: j.get("dragged_before_lift_mm", 0) > 10, fell_over_5mm=lambda j: j.get("fell_mm", 0) > 5, still_moving=lambda j: j.get("crept_mm", 0) > 1,
        leans_on_something=lambda j: bool(j.get("leans_on")), article_hit_the_room=lambda j: any(not h["from_start"] for h in j["article_hits"]), article_hit_the_room_1N_20ms=lambda j: any(h["peak_N"] > 1 and h["ms"] >= 20 for h in j["article_hits"]),
        short_robot_contact=lambda j: j["contacts"] > 0, set_down_over_10N_above_weight=lambda j: j.get("load_peak_N", 0) - j.get("weight_N", 0) > 10, barely_open=lambda j: j["task"] == "drawer" and j["open"] < 140 or j["task"] == "cupboard" and j["open"] < 28)
    for name, test in tests.items():
        hit = [(k, j) for k, j in yes.items() if test(j)]
        print(f"  {name:36s}{len(hit):4d}", [f"{j['task']} {k[0]} {k[1]} {k[2]}" for k, j in hit][:8])
    print("  turned over 45 degrees though not asked", sum(j["task"] not in ("cup", "mug", "bowl", "plate") and abs(j.get("turned", 0)) > 45 for j in yes.values()), dict(Counter(j["task"] for j in yes.values() if j["task"] not in ("cup", "mug", "bowl", "plate") and abs(j.get("turned", 0)) > 45)))
    for k, j in yes.items():
        for h in j["article_hits"]:
            if not h["from_start"]:
                print("   article hit", k, j["task"], h)
        if j["contacts"]:
            print("   short robot contact", k, j["task"], j["contacts"], j["hits"][:2])


main()
