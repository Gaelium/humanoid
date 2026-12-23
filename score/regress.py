"""The 30-request regression the lead runs after every merge. 15 minutes on one worker with the Python stepper.

    python -m score.regress submit NAME     commit first; NAME must be new for every commit
    python -m simq wait NAME --timeout 540
    python -m score.regress check NAME      exit 1 if any verdict changed or a run is missing
    python -m score.regress accept NAME     make NAME the new reference, after every change is explained

The first 30 requests of dev150 hold every task once in a familiar and once in an unfamiliar room. The known-room
controller runs them with no error and as a first build. The reference is score/regress30.json. A changed final state
with the same verdict is reported and does not fail: it only says that the merge was not meant to be bit-identical.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import tempfile

from . import sets, table

REFERENCE = Path(__file__).resolve().parent / "regress30.json"
CONDITIONS = ("none", "firstbuild")
SAME = ("executed", "delivered_with_touch", "delivered", "strict", "cause")


def jobs(**more):
    return [dict(set=sets.DEV, index=i, controller="known", conditions=list(CONDITIONS), **more) for i in range(30)]


def rows(name):
    runs, bad = table.load([name], table.ODD)
    return {f"{r['request']['index']} {r['condition']['name']}": table.compact(r) for r in runs}, bad, {r["commit"] for r in runs}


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
    ap.add_argument("do", choices=("submit", "check", "accept"))
    ap.add_argument("name")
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
    new, bad, commits = rows(a.name)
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
    for c in CONDITIONS:
        n = [r for k, r in new.items() if k.endswith(c)]
        print(f"{c}: delivered with touch {sum(r['delivered_with_touch'] for r in n)} of {len(n)}, reference {old['with_touch'][c]} of 30 ({old['commit'][:9]})")
    print(f"same final state in {same} of {len(old['runs'])} runs; {len(changed)} verdicts changed")
    print("\n".join(changed + [f"NO RESULT {x}" for x in bad]))
    sys.exit(bool(changed or bad))


if __name__ == "__main__":
    main()
