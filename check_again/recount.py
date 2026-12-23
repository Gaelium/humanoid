"""The headline of a batch counted again from raw numbers. Imports nothing from score/.

    python -m check_again.recount BATCH [BATCH ...]
    python -m check_again.recount same A B       the same requests in two batches: final states and verdicts

Written from CLAUDE.md (owner answer 4, the orders of 22 and 23 December) and the gate limits in robot/home.py. The end state comes from the
measured numbers, not from the event list. What a touch was is taken from its phase, times and force; its speed is not in the record, so there
the scorer's own word ("fault") is used and counted.
"""
from collections import Counter, defaultdict
from math import sqrt
import sys

from .show import last

TURNED, WIPED = {"cup", "mug", "plate", "bowl"}, {"scrubber", "palmbrush"}


def runs(name):
    for x in last(name):
        if x["status"] == "done":
            yield from x["record"]["runs"]
        else:
            for n in x["params"].get("conditions", ()):
                yield dict(request=dict(index=x["params"]["index"], task="?"), controller=x["params"]["controller"], options={}, condition=dict(name=n), executed=False, failed=True)


def headline(r):
    """(with touch, delivered, strict, [what does not fit])"""
    odd = []
    if not r["executed"] or "broke" in r["metrics"] or {"solver", "error"} & set(r["events"]):
        return False, False, False, odd
    m, task, ev = r["metrics"], r["request"]["task"], set(r["events"])
    seen = m["observed"]
    if task == "drawer":
        right = m["open_result"] >= 120.
    elif task == "cupboard":
        right = m["open_result"] >= 24.
    else:
        right = m["end_mm"] <= 25. and m["tilt_deg"] <= 12. and m["speed_m_s"] <= .05 and m["supported_s"] >= .25 - 1e-6
        right &= task not in TURNED or m["heading_deg"] <= 10.
        right &= task not in WIPED or m["stroke_mm"] >= 120. and m["peak_scrub_N"] <= 30.
    right &= bool(m["free"]) and seen["drop"] is None and not ev & {"tip", "schedule"}
    hit = "collision" in ev
    good = []
    spans = [(a[1], b[1]) for a, b in zip(seen["phases"], [*seen["phases"][1:], ["", 1e9]]) if a[0].startswith("+feel")]
    for z in seen["touches"]:
        mine = any(a - .0051 <= z["start"] < b and z["end"] <= b + .3051 for a, b in spans) and z["end"] < seen["windows"]["grip"]
        if mine and z["fault"] in (None,):
            good.append(z)
        elif mine != (z["fault"] is None) and z["fault"] not in ("jaws", "article", "speed", "sinking"):
            odd.append(f"touch {z['start']}: mine {mine}, theirs {z['fault']}")
    peak = max((z["peak_N"] for z in seen["touches"]), default=0.)
    if peak != (seen["tip_N"] or 0.):
        odd.append(f"highest force {peak} against {seen['tip_N']}")
    if hit and not good and seen["accident_s"] is None:
        odd.append("a collision that nobody explains")
    delivered = right and not hit
    touch = right and peak <= 10. and (not hit or bool(good) and seen["accident_s"] is None)
    named = next((t for n, t in seen["phases"] if n == "Release"), 1e9)
    load = task not in ("plate", "bowl", "spoon") or m.get("peak_N") is not None and m["peak_N"] <= 10.
    return touch, delivered, delivered and not ev and m["screen_mm"] >= 0 and load and abs(named - seen["windows"]["release"]) <= .0075, odd


def wilson(k, n, z=1.96):
    c, h = (k + z * z / 2) / (n + z * z), z * sqrt(k * (n - k) / n + z * z / 4) / (n + z * z)
    return round(100 * (c - h), 1), round(100 * (c + h), 1)


def main(names):
    table, unequal, steppers = defaultdict(Counter), 0, Counter()
    for name in names:
        for r in runs(name):
            key = r["controller"], r["condition"]["name"]
            table[key]["n"] += 1
            if r.get("failed"):
                table[key]["job failed"] += 1
                continue
            *mine, odd = headline(r)
            steppers[r["stepper"] if r["executed"] else "refused"] += 1
            table[key].update(dict(zip(("touch", "delivered", "strict"), map(int, mine))))
            theirs = [r[k] for k in ("delivered_with_touch", "delivered", "strict")]
            if mine != theirs or odd:
                unequal += mine != theirs
                print("DIFFERS" if mine != theirs else "NOTE", name, r["request"]["index"], r["request"]["task"], *key, r["options"], "mine", mine, "theirs", theirs, odd)
    print(f"{sum(z['n'] for z in table.values())} runs, {unequal} verdicts differ, steppers {dict(steppers)}")
    for key, z in table.items():
        print("  ", *key, dict(z), "with touch, 95%:", wilson(z["touch"], z["n"]))


def same(a, b):
    key = lambda r: (r["controller"], r["request"]["index"], r["condition"]["name"])
    x, y = ({key(r): r for r in runs(n)} for n in (a, b))
    both = sorted(x.keys() & y.keys())
    for who, c in sorted({(k[0], k[2]) for k in both}):
        ks = [k for k in both if (k[0], k[2]) == (who, c)]
        ran = [k for k in ks if x[k]["executed"]]
        fields = ("executed", "delivered_with_touch", "delivered", "strict", "cause", "events")
        print(f"{a} against {b}, {who}, {c}: {len(ks)} requests {ks[0][1]}..{ks[-1][1]}, {len(ran)} executed, {sum(x[k]['hashes'].get('final') == y[k]['hashes'].get('final') for k in ran)} with the same final state, "
              f"{sum(all(x[k][f] == y[k][f] for f in fields) for k in ks)} with the same verdicts, cause and events")


if __name__ == "__main__":
    same(*sys.argv[2:]) if sys.argv[1] == "same" else main(sys.argv[1:])
