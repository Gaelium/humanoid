"""score/compare.py against a calculation of my own, on two invented pairs of batches and one real one.

    python -m check_again.pairs
"""
import copy
from fractions import Fraction
import io
import json
from math import comb
from pathlib import Path
import random
import tempfile
import contextlib

import numpy as np

from score import compare, table

from .show import RESULTS, last

NAMES = ("none", "tuned", "mid", "firstbuild")


def two_sided(g, l):
    """Exact chance of a split at least as uneven, by adding up all splits."""
    n = g + l
    return float(sum(Fraction(comb(n, k), 2 ** n) for k in range(n + 1) if abs(2 * k - n) >= abs(g - l)))


def by_signs(changes):
    """Product of (x^d + x^-d) / 2 as a polynomial with whole-number coefficients."""
    poly, d = {0: 1}, [abs(c) for c in changes if c]
    for c in d:
        new = {}
        for k, v in poly.items():
            for s in (c, -c):
                new[k + s] = new.get(k + s, 0) + v
        poly = new
    return float(Fraction(sum(v for k, v in poly.items() if abs(k) >= abs(sum(changes))), 2 ** len(d)))


def won(lines, who):
    """{(request, condition): headline} read straight from the result lines; a job without a result is a failure everywhere."""
    out = {}
    for x in lines:
        if x["status"] != "done":
            if x["params"]["controller"] == who[0] and x["params"].get("options", {}) == who[1]:
                out.update({(x["params"]["index"], n): False for n in x["params"]["conditions"]})
            continue
        for r in x["record"]["runs"]:
            if (r["controller"], r["options"]) == who:
                out[r["request"]["index"], r["condition"]["name"]] = bool(r["delivered_with_touch"])
    return out


def mine(a, b, condition):
    assert a.keys() == b.keys()
    ks = [k for k in a if k[1] == condition]
    gain, loss = [k[0] for k in ks if b[k] > a[k]], [k[0] for k in ks if b[k] < a[k]]
    per = {}
    for k in a:
        per[k[0]] = per.get(k[0], 0) + b[k] - a[k]
    return dict(n=len(ks), a=sum(a[k] for k in ks), b=sum(b[k] for k in ks), gained=sorted(gain), lost=sorted(loss), p=two_sided(len(gain), len(loss)),
                pooled_change=sum(per.values()), pooled_runs=len(a), better=sum(v > 0 for v in per.values()), worse=sum(v < 0 for v in per.values()), pooled_p=by_signs(list(per.values())))


def invent(template, seed, lift, n=150):
    """Two result files of n requests with invented verdicts. Old rooms, seeds and salts are real identities of dev150; everything else is made up."""
    from score import sets
    rng, files = random.Random(seed), []
    hard = [[rng.random() for _ in NAMES] for _ in range(n)]
    for who in range(2):
        lines = []
        for i in range(n):
            p = dict(set="dev150", index=i, controller="known", conditions=list(NAMES), **(dict(options=dict(feel=True)) if who else {}))
            if rng.random() < .03:
                lines.append(dict(job=f"{who}-{i}", batch="x", status=rng.choice(("error", "timeout")), record=None, error="invented", params=p, commit="0" * 40))
                continue
            rs = []
            for c, name in enumerate(NAMES):
                r = copy.deepcopy(template[name])
                r["request"].update({k: v for k, v in sets.identity("dev150", i).items()}, salt="1dbd3e59352c", start="held", offset="scene")
                ok = hard[i][c] * .6 + rng.random() * .4 < (.95, .85, .7, .5)[c] + lift * who * (c > 0)
                r.update(options=p.get("options", {}), delivered_with_touch=ok, delivered=ok, strict=False, cause="none" if ok else "gripping")
                rs.append(r)
            lines.append(dict(job=f"{who}-{i}", batch="x", status="done", record=dict(runs=rs), params=p, commit="0" * 40))
        files.append(lines)
    return files


def main():
    template = {r["condition"]["name"]: r for x in last("pkg2-cam11") + last("base01") if x["status"] == "done" for r in x["record"]["runs"]}
    bad = 0
    with tempfile.TemporaryDirectory() as d:
        def write(name, lines):
            path = Path(d) / f"{name}.jsonl"
            path.write_text("".join(json.dumps(x) + "\n" for x in lines))
            return str(path)
        cases = []
        for k, (seed, lift) in enumerate(((1, .06), (2, 0.))):
            a, b = invent(template, seed, lift)
            random.Random(9).shuffle(b)
            cases.append((f"invented {k + 1}", write(f"a{k}", a), write(f"b{k}", b), won(a, ("known", {})), won(b, ("known", dict(feel=True))), ()))
        base = str(RESULTS / "base01.jsonl")
        cases.append(("real: base01, camera against known, 40 requests", base + "@camera", base + "@known", won(last("base01"), ("camera", {})), won(last("base01"), ("known", {})), ("start",)))
        ps = {}
        for name, a, b, x, y, allow in cases:
            for condition in ("firstbuild", "mid"):
                z, m = compare.pair(compare.runs_of(a, allow), compare.runs_of(b, allow), condition), mine(x, y, condition)
                same = all(z[k] == m[k] for k in ("n", "a", "b", "pooled_change", "pooled_runs", "better", "worse", "gained", "lost")) and abs(z["p"] - m["p"]) < 1e-12 and abs(z["pooled_p"] - m["pooled_p"]) < 1e-12
                d_ = np.array([y[k] * 1. - x[k] for k in sorted(x) if k[1] == condition])
                boot = np.percentile(100 * d_[np.random.default_rng(1).integers(0, len(d_), (20000, len(d_)))].mean(axis=1), (2.5, 97.5))
                bad += not same
                ps[name, condition] = z["p"]
                print(f"{name}, {condition}: {m['a']}/{m['n']} -> {m['b']}/{m['n']}, {len(m['gained'])} gained, {len(m['lost'])} lost, p {m['p']:.5f}; pooled {m['pooled_change']:+d} of {m['pooled_runs']}, "
                      f"{m['better']} better, {m['worse']} worse, p {m['pooled_p']:.5f}; compare.py {'the same' if same else 'DIFFERS ' + json.dumps(z)}; 95% theirs {z['ci95_points']}, mine {boot.round(1).tolist()}")
        # Holm by its definition: reject in order while p_(i) <= alpha / (m - i); adjusted p is the smallest alpha that rejects
        three = [ps[c[0], "firstbuild"] for c in cases]
        order = sorted(three)
        holm = [min(1., max((len(three) - j) * order[j] for j in range(order.index(p) + 1))) for p in three]
        print("Holm over the three:", [round(p, 5) for p in holm], "compare.py the same:", np.allclose(holm, compare.holm(three)))
        bad += not np.allclose(holm, compare.holm(three))
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            table.main.__globals__["sys"].argv = ["score.table", "compare", cases[0][1], cases[0][2], "--also", cases[1][1], cases[1][2]]
            table.main()
        print(out.getvalue())
        # what must be refused
        lines = [json.loads(x) for x in Path(cases[0][2]).read_text().splitlines()]

        def refused(what, change, against=cases[0][1]):
            new = copy.deepcopy(lines)
            new = change(new) or new
            try:
                compare.pair(compare.runs_of(against), compare.runs_of(write("t", new)))
                print("ACCEPTED", what)
                return 1
            except ValueError as error:
                print("refused,", what + ":", str(error)[:140])
                return 0

        def each(f):
            def g(new):
                for x in new:
                    for r in (x["record"] or {}).get("runs", ()):
                        f(r)
            return g
        bad += refused("one request missing", lambda z: z[:-1])
        bad += refused("a request twice", lambda z: [*z, dict(z[0], job="again")])
        bad += refused("other seeds", each(lambda r: r["request"].update(seed=5)))
        bad += refused("another salt", each(lambda r: r["request"].update(salt="x")))
        bad += refused("the old start", each(lambda r: r["request"].update(start="plan")))
        bad += refused("another offset", each(lambda r: r["request"].update(offset="article")))
        bad += refused("a milder first build under the same name", each(lambda r: r["condition"].update(pos_mm=r["condition"]["pos_mm"] / 2)))
        bad += refused("the slow stepper", each(lambda r: r.update(stepper="python")))
        bad += refused("a condition left out in one job", lambda z: [dict(x, record=dict(runs=x["record"]["runs"][:3])) if i == next(j for j, y in enumerate(z) if y["record"]) else x for i, x in enumerate(z)])
    print("all as calculated here" if not bad else f"{bad} differences")


if __name__ == "__main__":
    main()
