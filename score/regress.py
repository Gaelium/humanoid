"""The 30-request regression the lead runs after every merge. 15 minutes on one worker with the Python stepper.

    python -m score.regress submit NAME     commit first; NAME must be new for every commit
    python -m simq wait NAME --timeout 540
    python -m score.regress check NAME      exit 1 if any verdict changed or a run is missing
    python -m score.regress accept NAME     make NAME the new reference, after every change is explained

The first 30 requests of dev150 hold every task once in a familiar and once in an unfamiliar room. The known-room
controller runs them with no error and as a first build. The reference is score/regress30.json. A changed final state
with the same verdict is reported and does not fail: it only says that the merge was not meant to be bit-identical.
A verdict that changes only because a newer rule counts now (hard hits, pushes: score/verdict.py) is counted apart while the reference is older than that rule.

    python -m score.regress equal NAME OTHER        every run of NAME against the same run of OTHER, in every field that both have
"""
import argparse
from collections import Counter
import json
from pathlib import Path
import subprocess
import sys
import tempfile

from . import grazes, sets, table, verdict

REFERENCE = Path(__file__).resolve().parent / "regress30.json"
CONDITIONS = ("none", "firstbuild")
CLOCK = ("plan_s", "sim_s", "metrics.step_max_ms", "metrics.step_max_at", "metrics.steps_s", "metrics.make_s", "metrics.check_s", "metrics.plan_check_s", *(f"metrics.looks_s.{n}" for n in range(12)))      # how long the computer took
SAME = ("executed", "delivered_with_touch", "delivered", "strict", "cause")


def jobs(**more):
    return [dict(set=sets.DEV, index=i, controller="known", conditions=list(CONDITIONS), **more) for i in range(30)]


def rows(name):
    """-> (compact rows, failed jobs, commits, the same rows by the older rules 0 and 1 of verdict.rules)"""
    runs, bad = table.load([name], table.ODD)
    named = lambda rs: {f"{r['request']['index']} {r['condition']['name']}": table.compact(r) for r in rs}
    return named(runs), bad, {r["commit"] for r in runs}, [named(verdict.by(r, n) for r in runs) for n in range(verdict.NOW)]


def equal(name, other):
    """-> exit code. Compares whole records, not only verdicts."""
    a, b = ({grazes.key(r): r for r in table.load([n], table.ODD)[0]} for n in (name, other))
    both, places, same = a.keys() & b.keys(), Counter(), 0
    for k in sorted(both):
        d = [z for z in grazes.differ({n: v for n, v in a[k].items() if n not in ("commit", "machine")}, b[k]) if z[0] not in CLOCK]
        places.update(p for p, *_ in d)
        same += not d
        print(*(f"{' '.join(map(str, k))}: {p} {x!r} in {name}, {y!r} in {other}" for p, x, y in d[:8]), sep="\n", end="\n" * bool(d))
    only = [sorted({p for k in both for p in x[k]["metrics"].keys() - y[k]["metrics"].keys()}) for x, y in ((a, b), (b, a))]
    ran = [k for k in both if a[k]["executed"]]
    print(f"{same} of {len(both)} runs of {name} equal those of {other} in every field that both have, {len(a) - len(both)} are not in {other}; "
          f"same final state in {sum(a[k]['hashes'].get('final') == b[k]['hashes'].get('final') for k in ran)} of {len(ran)} executed ones")
    print(f"not compared: {', '.join(CLOCK)}; metrics only in {name}: {only[0] or 'none'}, only in {other}: {only[1] or 'none'}; differences by field: {dict(places) or 'none'}")
    return int(same < len(both) or len(both) < len(a) or not both)


def compare(old, new):
    """-> (runs with the same final state, [text of every changed or missing verdict])"""
    same, changed = 0, []
    for key, o in old.items():
        n = new.get(key)
        if n is None:
            changed.append(f"{key} {o['task']}: no result")
            continue
        same += n["final"] == o["final"]
        diff = [f"{k} {o[k]} -> {n[k]}" for k in SAME if o[k] != n[k]]
        if diff:
            changed.append(f"{key} {o['task']} {o['cell']}: {', '.join(diff)}; events {' '.join(o['events']) or '-'} -> {' '.join(n['events']) or '-'}")
    return same, changed


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("do", choices=("submit", "check", "accept", "equal"))
    ap.add_argument("name")
    ap.add_argument("other", nargs="?", help="for equal")
    ap.add_argument("--track", default="merge")
    ap.add_argument("--stepper", default="c", help="python: the reference; both must give the same final states")
    ap.add_argument("--start", default="held", help="plan: the start of the arms before 23 December (score/run.py)")
    a = ap.parse_args()
    if a.do == "submit":
        with tempfile.NamedTemporaryFile("w", suffix=".jsonl") as f:
            f.write("\n".join(map(json.dumps, jobs(stepper=a.stepper, start=a.start))))
            f.flush()
            sys.exit(subprocess.call([sys.executable, "-m", "simq", "submit", "--batch", a.name, "--track", a.track,
                                      "--entry", "score.run:one", "--jobs", f.name, "--note", "30-request regression"]))
    if a.do == "equal":
        sys.exit(equal(a.name, a.other or ap.error("equal wants two batches")))
    new, bad, commits, before = rows(a.name)
    if a.do == "accept":
        if bad or len(new) != 60 or len(commits) != 1:
            raise SystemExit(f"Not a complete batch of one commit: {len(new)} of 60 runs, {len(bad)} jobs failed")
        odd = [k for k, r in new.items() if r["start"] != "held" or r["executed"] and r["stepper"] != "c"]
        if odd:
            raise SystemExit(f"Not the ordinary start and stepper: {odd}")
        head = dict(batch=a.name, commit=commits.pop(), with_touch={c: sum(r["delivered_with_touch"] for k, r in new.items() if k.endswith(c)) for c in CONDITIONS})
        REFERENCE.write_text(json.dumps(head)[:-1] + ', "runs": {\n' + ",\n".join(f"{json.dumps(k)}: {json.dumps(r)}" for k, r in new.items()) + "\n}}\n")
        return print(f"{REFERENCE.name}: {head}")
    old = json.loads(REFERENCE.read_text())
    same, changed = compare(old["runs"], new)
    first = next(iter(old["runs"].values()))
    age = 0 if "hits" not in first else 1 if not any("scrapes" in (r.get("way") or ()) for r in old["runs"].values()) else verdict.NOW       # the newest rules that the reference knew
    through = [x for x in changed if x not in compare(old["runs"], before[age])[1]] if age < verdict.NOW else []
    why = "hard hits count now" if not age else "pushes and pressed brushes count now"
    for c in CONDITIONS:
        n = [r for k, r in new.items() if k.endswith(c)]
        print(f"{c}: delivered with touch {sum(r['delivered_with_touch'] for r in n)} of {len(n)}, reference {old['with_touch'][c]} of 30 ({old['commit'][:9]})")
    print(f"same final state in {same} of {len(old['runs'])} runs; {len(changed)} verdicts changed"
          + f", {len(through)} of them because {why}" * (age < verdict.NOW))
    print("\n".join([x + f"  ({why})" * (x in through) for x in changed] + [f"NO RESULT {x}" for x in bad]))
    sys.exit(bool(changed or bad))


if __name__ == "__main__":
    main()
