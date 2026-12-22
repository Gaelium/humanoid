"""Summarise plan-only screens (hardware variants, planner options) against a reference batch.

    python -m fable.screen fxdev06 fxhw-flatslim-02 fxhw-flatmixed-02 [--mode M] [--write NAME]

The reference is a tracked export (``fable/evidence/<name>.csv``) of an executed batch: a
request counts as planned there if it was credited. Each screen is a plan-only batch under
``.local/fable/runs/``; only the requests it contains are compared. A screen says how many
requests have a motion with positive clearance on that machine. It is not a completion result.
"""
import argparse
import csv
import json
import os
from collections import Counter, defaultdict
from pathlib import Path

ROOT = Path(os.environ.get("FABLE_ROOT") or Path(__file__).resolve().parents[1])
EVIDENCE = ROOT / "fable" / "evidence"
RUNS = ROOT / ".local" / "fable" / "runs"


def reference(name, mode):
    with (EVIDENCE / f"{name}.csv").open(newline="") as stream:
        return {(r["task"], r["cell"], int(r["seed"])): r["credited"] == "1"
                for r in csv.DictReader(stream) if r["mode"] == mode}


def screen(name):
    rows = [json.loads(line) for line in (RUNS / name / "runs.jsonl").read_text().splitlines() if line.strip()]
    config = json.loads((RUNS / name / "config.json").read_text())
    return rows, config


def blocked(row):
    """Deepest stage the search reached and the commonest pair that stopped it there."""
    search = row.get("search") or {}
    deep = search.get("deepest")
    pairs = (search.get("witnesses") or {}).get(deep) or {}
    top = max(pairs.items(), key=lambda kv: kv[1])[0] if pairs else ""
    return deep or "", top


def summarise(ref, names, mode="M"):
    base = reference(ref, mode)
    out = {"reference": ref, "mode": mode, "screens": {}}
    for name in names:
        rows, config = screen(name)
        tasks = defaultdict(Counter)
        reasons = Counter()
        lost = []
        for r in rows:
            key = (r["task"], r["cell"], int(r["seed"]))
            old, new = base[key], bool(r.get("planned"))
            for k in (r["task"], "all"):
                c = tasks[k]
                c["n"] += 1
                c["reference"] += old
                c["planned"] += new
                c["gain"] += new and not old
                c["loss"] += old and not new
            if not new:
                reasons[(r["task"], *blocked(r))] += 1
                if old:
                    lost.append([*key, *blocked(r)])
        out["screens"][name] = dict(
            options=json.loads(config["args"]["options"]), source_sha256=config["source_sha256"],
            requests=len(rows), errors=sum("error" in (r.get("events") or []) for r in rows),
            tasks={k: dict(v) for k, v in tasks.items()},
            blocked=[[*k, n] for k, n in reasons.most_common(12)], lost=sorted(lost))
    return out


def markdown(z):
    names = list(z["screens"])
    tasks = [t for t in next(iter(z["screens"].values()))["tasks"] if t != "all"] + ["all"]
    head = "| task | requests | reference (`%s`) | %s |" % (z["reference"], " | ".join(f"`{n}`" for n in names))
    lines = [head, "|---|---:|---:|" + "---:|" * len(names)]
    for t in tasks:
        first = z["screens"][names[0]]["tasks"][t]
        cells = []
        for n in names:
            c = z["screens"][n]["tasks"].get(t)
            cells.append("" if c is None else f"{c['planned']} (+{c['gain']}, -{c['loss']})")
        name = "**all**" if t == "all" else t
        lines.append(f"| {name} | {first['n']} | {first['reference']} | " + " | ".join(cells) + " |")
    return "\n".join(lines)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("reference")
    ap.add_argument("screens", nargs="+")
    ap.add_argument("--mode", default="M")
    ap.add_argument("--write", default="", help="store the summary as fable/evidence/<NAME>.json")
    a = ap.parse_args()
    z = summarise(a.reference, a.screens, a.mode)
    print(markdown(z))
    for name, s in z["screens"].items():
        print(f"\n{name}: options {s['options']}, source {s['source_sha256'][:12]}, {s['requests']} requests, "
              f"{s['errors']} errors")
        for task, stage, pair, n in s["blocked"]:
            print(f"  blocked {n:3d}  {task:6s} {stage:8s} {pair}")
        for row in s["lost"]:
            print("  lost", *row)
    if a.write:
        (EVIDENCE / f"{a.write}.json").write_text(json.dumps(z, indent=1, sort_keys=True) + "\n")
