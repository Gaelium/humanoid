"""Paired comparison of a Fable batch with the frozen Codex G7 rows (same request identities)."""
import argparse
import csv
import json
from collections import Counter, defaultdict
from math import sqrt
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BLOCKS = ("homesone", "homestwo", "homesthree", "homesfour", "homesfive")
CELLS = ("same", "item", "room", "both")
LOADED = ("plate", "bowl", "spoon")


def wilson(k, n, z=1.96):
    if not n:
        return 0., 0.
    p = k / n
    c = z * z / n
    mid = (p + c / 2) / (1 + c)
    half = z * sqrt(p * (1 - p) / n + c / (4 * n)) / (1 + c)
    return mid - half, mid + half


def baseline():
    rows = {}
    for name in BLOCKS:
        with open(ROOT / "evidence" / f"{name}.csv") as stream:
            for r in csv.DictReader(stream):
                rows[(r["task"], r["cell"], r["mode"], int(r["seed"]))] = r
    return rows


def credited(r):
    """Same credit rule as the registered G7 analysis applied to a Fable record."""
    if not r.get("executed"):
        return False, "path"
    if r.get("screen_mm") is None or r["screen_mm"] < 0:
        return False, "predicted"
    if not r["passed"]:
        return False, "action"
    if r["task"] in LOADED and not (r.get("peak_N") is not None and r["peak_N"] <= 10.):
        return False, "load"
    return True, "complete"


def load(batch):
    """Rows of one batch, or of several comma-separated batches that share no request."""
    rows, seen = [], {}
    for name in batch.split(","):
        path = ROOT / ".local" / "fable" / "runs" / name / "runs.jsonl"
        for line in path.read_text().splitlines():
            r = json.loads(line)
            key = (r["task"], r["cell"], r["mode"], r["seed"])
            if key in seen:
                raise ValueError(f"{key} is in both {seen[key]} and {name}")
            seen[key] = name
            rows.append(r)
    return rows


def report(batch, mode=None, verbose=False):
    base = baseline()
    rows = [r for r in load(batch) if mode in (None, r["mode"])]
    table = defaultdict(lambda: Counter())
    stages = defaultdict(Counter)
    events = defaultdict(Counter)
    for r in rows:
        key = (r["task"], r["cell"], r["mode"], r["seed"])
        b = base[key]
        if b["room"] != r.get("room", b["room"]):
            raise ValueError(f"Room digest differs for {key}")
        ok, stage = credited(r)
        old = b["credited"] in ("1", "True")
        t = table[(r["task"], r["cell"], r["mode"])]
        t["n"] += 1
        t["new"] += ok
        t["old"] += old
        t["gain"] += ok and not old
        t["loss"] += old and not ok
        stages[(r["task"], r["mode"])][stage] += 1
        if not ok:
            label = ",".join(r.get("events") or [stage])[:60]
            if stage == "path" and r.get("search"):
                deep = r["search"].get("deepest")
                top = next(iter(r["search"].get("witnesses", {}).get(deep, {})), "")
                label = f"refused:{deep} {top}"[:70]
            elif stage == "path" and r.get("refusals"):
                label = "refused:" + next(iter(r["refusals"]))[:70]
            events[(r["task"], r["cell"] in ("room", "both"), r["mode"])][label] += 1
    modes = sorted({k[2] for k in table})
    tasks = []
    for k in table:
        if k[0] not in tasks:
            tasks.append(k[0])
    lines = []
    for m in modes:
        lines.append(f"mode {m}: credited new/old of n (gain, loss)")
        lines.append(f"{'task':10s}" + "".join(f"{c:>22s}" for c in CELLS))
        total = {c: Counter() for c in CELLS}
        for t in tasks:
            line = f"{t:10s}"
            for c in CELLS:
                x = table.get((t, c, m))
                if not x:
                    line += f"{'-':>22s}"
                    continue
                total[c].update(x)
                line += f"{x['new']:5d}/{x['old']:2d} of {x['n']:2d} (+{x['gain']},-{x['loss']})".rjust(22)
            lines.append(line)
        line = f"{'total':10s}"
        for c in CELLS:
            x = total[c]
            line += f"{x['new']:5d}/{x['old']:3d} of {x['n']:3d} (+{x['gain']},-{x['loss']})".rjust(22)
        lines.append(line)
        familiar = total["same"] + total["item"]
        changed = total["room"] + total["both"]
        for name, x in (("familiar rooms", familiar), ("changed rooms", changed)):
            if x["n"]:
                lo, hi = wilson(x["new"], x["n"])
                lines.append(f"  {name}: new {x['new']}/{x['n']} = {100 * x['new'] / x['n']:.1f}% "
                             f"[{100 * lo:.1f}, {100 * hi:.1f}]  old {x['old']}/{x['n']}  gains {x['gain']} losses {x['loss']}")
    if verbose:
        lines.append("remaining misses (task, changed room?, mode): top reasons")
        for k in sorted(events):
            lines.append(f"  {k}: {events[k].most_common(5)}")
    return "\n".join(lines)


FIELDS = ("run", "task", "cell", "mode", "seed", "room", "source", "executed", "screen_mm", "passed", "credited",
          "stage", "peak_N", "events", "old_credited", "old_stage")


def export(batch, name=None):
    """Write the compact tracked record of a batch: one CSV row per attempt and a manifest.

    ``batch`` may join several batches with commas; ``name`` then names the record.

    The CSV holds the request identity, the room digest, the frozen-source digest and the
    outcome, paired with the frozen Codex row. Raw metrics stay in the local ledger.
    """
    base = baseline()
    out = ROOT / "fable" / "evidence"
    out.mkdir(exist_ok=True)
    parts = batch.split(",")
    name = name or batch
    if "," in name:
        raise ValueError("Name the joined record with --name")
    rows = sorted(load(batch), key=lambda r: (r["mode"], r["block"], r["index"]))
    tally = defaultdict(Counter)
    with open(out / f"{name}.csv", "w", newline="") as stream:
        w = csv.DictWriter(stream, FIELDS, lineterminator="\n")
        w.writeheader()
        for r in rows:
            b = base[(r["task"], r["cell"], r["mode"], r["seed"])]
            if r.get("room") != b["room"]:
                raise ValueError(f"Room digest of {r['run']} differs from the frozen row")
            ok, stage = credited(r)
            old = b["credited"] in ("1", "True")
            peak = r.get("peak_N")
            w.writerow(dict(run=r["run"], task=r["task"], cell=r["cell"], mode=r["mode"], seed=r["seed"],
                            room=r.get("room", ""), source=r.get("source", ""), executed=int(bool(r.get("executed"))),
                            screen_mm="" if r.get("screen_mm") is None else f"{r['screen_mm']:.3f}",
                            passed=int(bool(r.get("passed"))), credited=int(ok), stage=stage,
                            peak_N="" if peak is None else f"{peak:.3f}", events=" ".join(r.get("events") or ()),
                            old_credited=int(old), old_stage=b.get("stage", "")))
            group = "familiar" if r["cell"] in ("same", "item") else "changed"
            for key in ((r["mode"], group), (r["mode"], "all")):
                t = tally[key]
                t["n"] += 1
                t["new"] += ok
                t["old"] += old
                t["gain"] += ok and not old
                t["loss"] += old and not ok
    summary = {}
    for (mode, group), t in sorted(tally.items()):
        lo, hi = wilson(t["new"], t["n"])
        summary[f"{mode}/{group}"] = dict(t, wilson95=[round(lo, 4), round(hi, 4)])
    batches = []
    for part in parts:
        config = json.loads((ROOT / ".local" / "fable" / "runs" / part / "config.json").read_text())
        batches.append(dict(batch=part, revision=config.get("revision"), source_sha256=config.get("source_sha256"),
                            dirty=config.get("dirty"), args=config.get("args")))
    manifest = dict(name=name, batches=batches, attempts=len(rows), rooms_equal_frozen=len(rows), summary=summary,
                    note="Development data: G7 requests were inspected while this code was written.")
    (out / f"{name}.json").write_text(json.dumps(manifest, indent=1, sort_keys=True) + "\n")
    return manifest


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("batch")
    ap.add_argument("--mode")
    ap.add_argument("-v", "--verbose", action="store_true")
    ap.add_argument("--export", action="store_true", help="write fable/evidence/<name>.csv and .json")
    ap.add_argument("--name", help="record name when several batches are joined with commas")
    a = ap.parse_args()
    print(report(a.batch, a.mode, a.verbose))
    if a.export:
        print(json.dumps(export(a.batch, a.name)["summary"], indent=1))
