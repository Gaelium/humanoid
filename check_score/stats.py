"""Counting in score/table.py, and a paired test. python -m check_score.stats"""
import contextlib
import copy
import io
from itertools import product
import json
from math import comb, sqrt
from pathlib import Path
import tempfile

import numpy as np

from score import observe, table, verdict

RESULTS = Path(__file__).resolve().parents[2] / "simq" / "results"


def wilson(k, n, z=1.96):
    """Ends of the set of p that the score test does not reject, by bisection, not by the formula."""
    def end(sign):
        lo, hi = (k / n, 1.) if sign > 0 else (0., k / n)
        for _ in range(80):
            p = (lo + hi) / 2
            inside = abs(k / n - p) <= z * sqrt(p * (1 - p) / n)
            lo, hi = ((p, hi) if inside else (lo, p)) if sign > 0 else ((lo, p) if inside else (p, hi))
        return (lo + hi) / 2
    return end(-1), end(1)


def lines(name):
    return [json.loads(x) for x in (RESULTS / f"{name}.jsonl").read_text().splitlines()]


def ask(rows, folder, name="x"):
    path = Path(folder) / f"{name}.jsonl"
    path.write_text("".join(json.dumps(x) + "\n" for x in rows))
    runs, bad = table.load([str(path)])
    return table.summary(runs), runs, bad


def find(rows, condition, rooms="all"):
    return next(z for z in rows if z["condition"] == condition and z["rooms"] == rooms)


def mcnemar(gain, loss):
    n, k = gain + loss, min(gain, loss)
    return min(1., 2 * sum(comb(n, i) for i in range(k + 1)) / 2 ** n)


def paired(a, b, draws=100000):
    """a, b: {(request, condition): bool} of two controllers. Per condition the exact McNemar test; over all conditions
    a sign-flip test on whole requests, because the conditions of one request share the plan, the direction and the noise."""
    keys = a.keys() & b.keys()
    out = dict(missing=len(a.keys() ^ b.keys()))
    for c in dict.fromkeys(k[1] for k in sorted(keys)):
        g = sum(b[k] and not a[k] for k in keys if k[1] == c)
        l = sum(a[k] and not b[k] for k in keys if k[1] == c)
        out[c] = dict(n=sum(k[1] == c for k in keys), gain=g, loss=l, p=mcnemar(g, l))
    d = np.array([sum(int(b[k]) - int(a[k]) for k in keys if k[0] == q) for q in sorted({k[0] for k in keys})])
    flips = np.random.default_rng(0).choice([-1, 1], (draws, len(d)))
    out["all"] = dict(requests=len(d), change=int(d.sum()), p=float((1 + (np.abs(flips @ d) >= abs(d.sum())).sum()) / (1 + draws)))
    return out


def observer():
    """Sequences of ticks (number, phase, force of hand a or None, jaws closed) that a controller can make."""
    def play(*ticks):
        o, t = observe.Observer(), 0.
        flag = run = 0.
        for n, phase, force, closed in ticks:
            for _ in range(n):
                o.closed = "a" if closed else ""
                o.contact(t, phase, {} if force is None else dict(a=force), dict(a="alpad"), False, .005)
                run = run + .005 if force is not None else 0.
                flag = max(flag, run)
                t += .005
        seen = dict(o.contacts(), windows=dict(grip=5., take=6., release=9., stop=12., share=None), drop=None, at_release=None)
        r = dict(executed=True, refusal=None, events=["collision"] * (flag >= .02 - 1e-9), request=dict(task="mug"),
                 metrics=dict(screen_mm=1., free=True, observed=seen))
        return dict(old_collision=flag >= .02 - 1e-9, accident_s=seen["accident_s"], feel_N=seen["feel_N"], tip_N=seen["tip_N"],
                    with_touch=verdict.delivered_with_touch(r), delivered=verdict.delivered(r))
    soft = [(5, "+feel", None, 0), (20, "+feel", 6., 0), (10, "+feel", None, 0)]
    cases = dict(
        soft=soft, hard=[*soft, (20, "+feel", 90., 0), (10, "+feel", None, 0)],
        hard_then_closed_for_two_ticks=[*soft, (20, "+feel", 90., 0), (2, "+feel", 90., 1), (10, "+feel", None, 0)],
        hard_and_left_310_ms_after_feeling=[*soft, (20, "+feel", 90., 0), (62, "Enter", 90., 0), (10, "Enter", None, 0)],
        hard_for_15_ms=[(5, "+feel", None, 0), (3, "+feel", 90., 0), (10, "+feel", None, 0)],
        brush_90_N_15_ms_each_25_ms_in_a_carry=[*[(3, "Transfer", 90., 1), (2, "Transfer", None, 1)] * 20],
        one_tick_of_feeling_every_300_ms=[(5, "Enter", None, 0), *[(1, "+feel", 6., 0), (59, "Enter", 6., 0)] * 5, (10, "Enter", None, 0)])
    for name, ticks in cases.items():
        print(f"  {name}: {play(*ticks)}")


def main():
    worst = max(max(abs(x - y) for x, y in zip(wilson(k, n), table.wilson(k, n))) for n in (1, 5, 30, 75, 150, 1500) for k in range(0, n + 1, max(1, n // 30)))
    print(f"Wilson: largest difference between the formula and the inverted score test {worst:.1e}")
    x = lines("pkg2-reg04")
    with tempfile.TemporaryDirectory() as d:
        rows, runs, bad = ask(x, d)
        z = find(rows, "firstbuild")
        print("reg04 firstbuild:", {k: z[k] for k in ("n", "ran", "with_touch", "wilson95", "causes")}, "sum of causes", sum(z["causes"].values()))
        assert all(w["n"] == w["with_touch"] + sum(w["causes"].values()) for w in rows)
        lost = next(y for y in x if not y["record"]["runs"][1]["delivered_with_touch"])
        broken = [dict(y, status="timeout", record=None, error="timeout") if y is lost else y for y in x]
        rows, runs, bad = ask(broken, d)
        z2 = find(rows, "firstbuild")
        print(f"one failed request turned into a timed-out job: {z['with_touch']}/{z['n']} -> {z2['with_touch']}/{z2['n']}, jobs without a result {len(bad)}; "
              f"none {find(rows, 'none')['with_touch']}/{find(rows, 'none')['n']}")
        rows, runs, bad = ask([dict(x[0], status="error", record=None, error="died"), *x], d)
        print(f"a results FILE with an error line and the retried line of the same job: n {find(rows, 'none')['n']}, jobs without a result {len(bad)} (batch names keep the last line only)")
        try:
            ask([*x, x[0]], d)
            print("the same run twice: accepted")
        except ValueError as e:
            print("the same run twice: refused,", e)
        slow = copy.deepcopy(x)
        for y in slow[:3]:
            for r in y["record"]["runs"]:
                r["stepper"] = "python: no compiler"
        slow[3]["record"]["runs"][0]["request"]["legacy"] = True
        rows, runs, bad = ask(slow, d)
        out = table.text(rows, runs, bad)
        print("six runs on another stepper, one legacy run:", [t for t in out.splitlines() if t.startswith("steppers")], "| n still", find(rows, "none")["n"], "| legacy named:", "legacy" in out)
        print("stepper in the compact rows of --out:", "stepper" in table.compact(runs[0]))
        two = copy.deepcopy(x)
        for y in two:
            for r in y["record"]["runs"]:
                r["options"] = dict(feel=True)
        rows, runs, bad = ask([*x, *two], d)
        print("known against known with an option: paired lines in the table", sum(t.startswith("  same requests") for t in table.text(rows, runs, bad).splitlines()), table.pairs(runs))
    print("observer and verdict on made sequences")
    observer()
    print("paired test: smallest gains with p < 0.05 two-sided at 0, 1, 2, 3, 5 losses:",
          {l: next(g for g in range(200) if mcnemar(g, l) < .05 and g > l) for l in (0, 1, 2, 3, 5)})
    for name in ("base01",):
        got = dict(known={}, camera={})
        for y in lines(name):
            for r in (y["record"] or {}).get("runs", ()):
                got[r["controller"]][r["request"]["index"], r["condition"]["name"]] = r["delivered_with_touch"]
        print(f"{name} so far, known against camera, as an example of the test:", paired(got["camera"], got["known"]))


if __name__ == "__main__":
    main()
