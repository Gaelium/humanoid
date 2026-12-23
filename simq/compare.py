"""Do two sets of runs reach the same verdicts? For a new stepper, machine or solver against a reference.

    python -m simq compare score/error_test_runs.csv BATCH [--verdict strict] [--need 98]

Each side is a batch name, a results JSONL file or a CSV with the columns of score/error_test_runs.csv.
Runs are matched by request and condition. Every disagreement is printed, then the agreement as a count and
what is missing on either side. Exit code 1 when the agreement is below --need percent or nothing matched.
"""
import csv
import json
from pathlib import Path
import sys

from . import store

VERDICT = ("strict", "passed", "strict_pass")


def load(name):
    """-> ({request: run}, number of jobs that gave no result). Reads run/1 records and the older flat ones."""
    path = Path(name)
    if path.suffix == ".csv":
        with open(path) as f:
            return index(csv.DictReader(f), name), 0
    lines = [json.loads(x) for x in path.read_text().splitlines()] if path.exists() else store.results(name)
    if not lines:
        raise SystemExit(f"No results for {name}")
    done = [x["record"] for x in lines if x["status"] == "done"]
    return index((r for x in done for r in x.get("runs", [x])), name), len(lines) - len(done)


def index(runs, name):
    out = {}
    for r in runs:
        q, c = r.get("request", r), r["condition"]
        key = (q.get("set", q.get("block")), int(q["index"]), q["task"], q["cell"], c["name"] if isinstance(c, dict) else c)
        if key in out:
            raise SystemExit(f"{name} has two runs of {key}")
        out[key] = r
    return out


def verdict(r, name):
    for k in (name,) if name else VERDICT:
        if k in r:
            return bool(int(r[k]))
    raise SystemExit(f"A run has no verdict {name or VERDICT}")


def events(r):
    e = r.get("events") or []
    return " ".join(e if isinstance(e, list) else e.replace(";", " ").replace("|", " ").split()) or "none"


def number(r, *names):
    for m in (r, r.get("metrics", {})):
        for k in names:
            if m.get(k) not in (None, ""):
                return m[k]


def compare(a, b, name=None, need=98.):
    (x, lost_x), (y, lost_y) = load(a), load(b)
    both = [k for k in x if k in y]
    same, bits, hashed, worst = 0, 0, 0, 0.
    for k in both:
        p, q = verdict(x[k], name), verdict(y[k], name)
        same += p == q
        if p != q:
            print("DIFFERS", *k, "|", "pass" if p else "fail", events(x[k]), "|", "pass" if q else "fail", events(y[k]))
        ends, hashes = [[f(z[k]) for z in (x, y)] for f in (lambda r: number(r, "end_mm"), lambda r: number(r.get("hashes", r), "final", "final_sha256"))]
        if None not in ends:
            worst = max(worst, abs(float(ends[0]) - float(ends[1])))
        if None not in hashes:
            hashed, bits = hashed + 1, bits + (hashes[0] == hashes[1])
    share = 100 * same / len(both) if both else 0.
    print(f"same verdict {same} of {len(both)} ({share:.1f}%, need {need:g}%); same final state {bits} of {hashed} with a hash; "
          f"largest end-position difference {worst:.3g} mm")
    print(f"only in {a}: {len(x) - len(both)}; only in {b}: {len(y) - len(both)}; jobs without a result: {lost_x} and {lost_y}")
    return bool(both) and share >= need


def main(a, b, name, need):
    sys.exit(0 if compare(a, b, name, need) else 1)
