"""base03 before and after, row by row. No simulation, nothing of score/ is used for the comparison.

    python -m check_fifth_b.rows_b BEFORE.jsonl BEFORE.json
"""
from collections import Counter
import json
from pathlib import Path
import subprocess
import sys

from check_fifth.rows import flat, rows, runs

ROOT = Path(__file__).resolve().parents[1]
VERDICT = ("executed", "delivered_with_touch", "delivered", "strict", "cause", "refusal", "events", "event_s")
finger = lambda z: z["part"][2:] == "pad" == z["thing"][2:]


def last(path):
    out = {}
    for x in map(json.loads, Path(path).read_text().splitlines()):
        out[x["job"]] = x
    return out


def main():
    a, b = last(sys.argv[1]), rows("base03")
    git = lambda c: json.loads(subprocess.run(["git", "show", f"{c}:score/results/base03.json"], cwd=ROOT, capture_output=True, text=True, check=True).stdout)
    before, after = git("52965fc"), git("2c4f6ca")
    print("the before file is the committed one of 52965fc:", json.loads(Path(sys.argv[2]).read_text()) == before)
    old = {(r["controller"], r["request"]["index"], r["condition"]["name"]): r for x in a.values() for r in x["record"]["runs"]}
    new, was = runs("base03"), runs("base02")
    print("jobs", len(a), len(b), "rows", len(old), len(new), "same keys", old.keys() == new.keys(), "| the job lines but for the runs differ in", Counter(k for j in a for k in a[j] if k != "record" and a[j][k] != b[j].get(k)),
          Counter(k for j in a for k in a[j]["record"] if k != "runs" and a[j]["record"][k] != b[j]["record"].get(k)))
    n, where, up = Counter(), Counter(), []
    for k, o in old.items():
        r = new[k]
        n["rows"] += 1
        for f in VERDICT:
            n[f"{f} differs"] += o[f] != r[f]
        date = lambda z: (z["metrics"].get("observed") or {}).get("accident_s")
        n["date differs"] += date(o) != date(r)
        n["stage differs"] += o["metrics"].get("stage") != r["metrics"].get("stage")
        n["final or other hash differs"] += o["hashes"] != r["hashes"]
        strip = lambda z: flat(dict(z, metrics={q: v for q, v in z["metrics"].items() if q not in ("hits", "hit_count")}))
        n["anything but the hits differs"] += strip(o) != strip(r)
        p, q = o["metrics"].get("hits") or [], r["metrics"].get("hits") or []
        n["old hits"] += len(p)
        n["new hits"] += len(q)
        n["hits differ"] += p != q
        n["hits differ but for finger on finger"] += [z for z in p if not finger(z)] != [z for z in q if not finger(z)]
        n["hit_count is not the length of the list"] += r["executed"] and r["metrics"]["hit_count"] != len(q)
        n["two entries of one pair in both orders, old"] += len({(z["part"], z["thing"]) for z in p} & {(z["thing"], z["part"]) for z in p if finger(z)}) > 0
        n["two entries of one pair in both orders, new"] += len({(z["part"], z["thing"]) for z in q} & {(z["thing"], z["part"]) for z in q if finger(z)}) > 0
        n["a hit over 10 N and the headline"] += bool(q) and r["delivered_with_touch"]
        n["headline is base02's without the hits"] += r["delivered_with_touch"] == (was[k]["delivered_with_touch"] and not q)
        if p != q:
            m = lambda zs: max((z["peak_N"] for z in zs if finger(z)), default=0.)
            up.append((round(m(q) - m(p), 2), k, m(p), m(q)))
            where[k[0], k[2]] += 1
    print(dict(n))
    print("rows with other hits", len(up), "in", len({k[:2] for _, k, *_ in up}), "jobs", dict(where), "| hardest finger pair up in", sum(z[0] > 0 for z in up), "down in", sum(z[0] < 0 for z in up), [z for z in up if z[0] < 0], "| most up", max(up), "| came in", [z for z in up if not z[2]])
    print("committed table: anything but runs differs in", [k for k in before if k != "runs" and before[k] != after.get(k)], [k for k in after if k not in before], "| table rows equal", before["table"] == after["table"])
    c = Counter()
    for x, y in zip(before["runs"], after["runs"], strict=True):
        c.update([q for q in {*x, *y} if x.get(q) != y.get(q)] or ["same"])
    print("committed runs, fields that differ:", dict(c))
    same = sum(all(z[f] == new[z["controller"], z["index"], z["condition"]][f] for f in ("delivered_with_touch", "delivered", "strict", "cause", "events", "executed")) for z in after["runs"])
    print("committed runs with the verdict of the batch", same, "of", len(after["runs"]), "| totals", {f: sum(z[f] for z in after["runs"]) for f in ("delivered_with_touch", "delivered", "strict")})
    # my own reading of the 84 runs of chk5-raw against the new base03: no new simulation
    g = [z for x in rows("chk5-raw").values() for z in x["record"]["read"]]
    flip = lambda u, v: tuple(sorted((u, v)))
    ok = {}
    for name, z in (("before", old), ("after", new)):
        ok[name] = 0
        for x in g:
            his = sorted((flip(h["part"], h["thing"]), h["start"], h["end"], h["peak_N"]) for h in z[x["controller"], x["index"], x["condition"]]["metrics"]["hits"])
            mine = sorted((flip(*h["pair"]), h["start"], h["end"], h["peak"]) for h in x["mine"]["hits"])
            ok[name] += len(his) == len(mine) and all(u[0] == v[0] and abs(u[1] - v[1]) < 2e-5 and abs(u[2] - v[2]) < 2e-5 and abs(u[3] - v[3]) < .011 for u, v in zip(his, mine))
    print("my lists of chk5-raw equal base03's in", ok, "of", len(g))


if __name__ == "__main__":
    main()
