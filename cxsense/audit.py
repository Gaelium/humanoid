"""Independent read-only audit of one-view G8 claims. No Fable code is imported."""
import argparse
import csv
from hashlib import sha256
from io import StringIO
import json
import math
from pathlib import Path
import subprocess

from .stats import elapsed, paired

ROOT = Path(__file__).resolve().parents[1]
FABLE = "9824e719022a6a34198d291a9e92998af14a4aaa"
CHECKPOINT = "0db3004dc9689f8f8f0aa4af2199df5ce8d044ee"
LOAD = {"bowl", "plate", "spoon"}
MODES = "MEAS"


def git_file(rev, path):
    return subprocess.check_output(["git", "show", f"{rev}:{path}"], cwd=ROOT)


def unique(rows, fields):
    table = {}
    ids = set()
    for row in rows:
        key = tuple(row[k] for k in fields)
        if key in table or ("run" in row and row["run"] in ids):
            raise ValueError(f"Duplicate request or attempt for {key}")
        table[key] = row
        ids.add(row.get("run"))
    return table


def checkpoint():
    def read(name):
        return csv.DictReader(StringIO(git_file(CHECKPOINT, f"evidence/{name}").decode()))
    side = unique(read("sides.csv"), ("task", "cell"))
    main = unique(read("sight.csv"), ("task", "cell", "mode"))
    cases = json.loads(git_file(CHECKPOINT, "scenes/sightmove.json"))["cases"]
    if (len(side) != 75 or len(main) != 225
            or set(side) != {(c["task"], c["cell"]) for c in cases}):
        raise ValueError("G8 inventory differs from 75 requests")
    result = {}
    for c in cases:
        key = c["task"], c["cell"]
        s = side[key]
        for mode in MODES:
            r = main[key + ("A" if mode == "S" else mode,)]
            if (r["room"] != s["room"] or int(r["seed"]) != c["seed"]
                    or r["initial_state"] != s["after_initial_state"]):
                raise ValueError(f"Checkpoint linkage mismatch on {key}")
            if mode == "S":
                run, credit = s["after_run"], s["after_accepted"]
            else:
                run, credit = r["run"], r["accepted"]
            result[(*key, mode)] = dict(run=run, seed=c["seed"], room=r["room"],
                                        state=r["initial_state"], image=s["image"],
                                        credited=int(credit))
    return result


def flag(x):
    if str(x) not in ("0", "1"):
        raise ValueError("Expected a binary flag")
    return int(x)


def score(r):
    """Apply the event, predicted clearance and load gates independently of exports."""
    executed, raw = flag(r["executed"]), flag(r["passed"])
    if raw and (not executed or r["events"]):
        raise ValueError("Contradictory raw pass")
    if not executed:
        return 0
    screen = float(r["screen_mm"])
    if not math.isfinite(screen):
        raise ValueError("Missing finite planner clearance")
    if r["task"] in LOAD:
        peak = r.get("peak_N")
        if peak is None or peak == "" or not math.isfinite(float(peak)) or float(peak) < 0:
            raise ValueError("Missing support load")
        if float(peak) > 10:
            return 0
    return int(raw and screen >= 0)


def verify(table, base, source, local=False):
    if set(table) != set(base):
        raise ValueError("Incomplete or additional requests")
    for key, row in table.items():
        ref = base[key]
        if (not row["source"] or row["source"] != source[:12] or int(row["seed"]) != ref["seed"]
                or row["room"] != ref["room"]):
            raise ValueError(f"Wrong source, seed or room on {key}")
        if len(row["room"]) != 64:
            raise ValueError("Missing room digest")
        if row["mode"] in ("A", "S"):
            image = row["image_sha256"] if local else row["image"]
            if len(image) != 64 or image != ref["image"]:
                raise ValueError(f"Frame discrepancy on {key}")
            if local and row["initial_sha256"] != ref["state"]:
                raise ValueError(f"Initial state differs on {key}")
        if local:
            if row["executed"] and row["metrics"]["initial_sha256"] != ref["state"]:
                raise ValueError(f"Execution initial state differs on {key}")
            if row.get("reused_from"):
                control = table[key[:2] + ("A",)]
                if (key[2] != "S" or row["reused_from"] != control["run"]
                        or any(row.get(k) != control.get(k) for k in
                               ("estimate", "image_sha256", "room", "path_sha256", "metrics",
                                "events", "plan_s", "sim_s", "credited"))):
                    raise ValueError(f"Invalid reused row on {key}")
        elif (row["old_run"] != ref["run"] or flag(row["old_credited"]) != ref["credited"]):
            raise ValueError(f"Wrong comparator on {key}")
        if not local and row["executed"] == "1" and (float(row["screen_mm"]) == 0
                or row["task"] in LOAD and float(row["peak_N"]) == 10):
            raise ValueError(f"Rounded value on acceptance boundary for {key}")
        if score(row) != flag(row["credited"]):
            raise ValueError(f"Score mismatch on {key}")


def compare(table, base, cross=False):
    result = {}
    for mode in MODES:
        group = {k[:2]: r for k, r in table.items() if k[2] == mode}
        if not group:
            continue
        comparison = "S" if cross and mode == "A" else mode
        after = {k: score(r) for k, r in group.items()}
        before = {k: int(base[k + (comparison,)]["credited"]) for k in group}
        out = paired(after, before)
        out.update(raw=sum(int(r["passed"]) for r in group.values()),
                   refused=sum(not int(r["executed"]) for r in group.values()),
                   comparator_mode=comparison)
        if all("plan_s" in r for r in group.values()):
            out.update(reused=sum(bool(r.get("reused_from")) for r in group.values()),
                       plan_s=elapsed([r["plan_s"] for r in group.values()]))
        result[mode] = out
    return result


def audit(runs=None):
    base = checkpoint()
    report = {"checkpoint": CHECKPOINT, "fable": FABLE, "committed": {}}
    frozen = {}
    for name in ("fxsight02", "fxsight07"):
        path = "fable/evidence/" + name
        csv_bytes = git_file(FABLE, path + ".csv")
        meta = json.loads(git_file(FABLE, path + ".json"))
        table = unique(csv.DictReader(StringIO(csv_bytes.decode())), ("task", "cell", "mode"))
        verify(table, base, meta["source_sha256"])
        frozen[name] = table
        report["committed"][name] = dict(
            csv_sha256=sha256(csv_bytes).hexdigest(), source_sha256=meta["source_sha256"],
            dirty=meta["dirty"], counts_vs_checkpoint=compare(table, base),
            A_vs_checkpoint_S=compare(table, base, True)["A"])
    if runs is None:
        return report

    # Owner-local observations remain a separate evidence tier. Read only the
    # listed result files. Never load modules, input scenes, or source archives.
    report["local_only"] = {}
    reference = None
    src = report["committed"]["fxsight07"]["source_sha256"]
    for number in (7, 8, 9, 10, 11):
        name = f"fxsight{number:02d}"
        modes = MODES if number == 7 else "AS"
        tasks = {9: {"plate", "bowl", "bin"}, 10: {"plate", "bowl", "bin"}, 11: {"bowl"}}.get(number)
        expected = {k: v for k, v in base.items() if k[2] in modes and (not tasks or k[0] in tasks)}
        data = (Path(runs) / name / "runs.jsonl").read_bytes()
        meta = json.loads((Path(runs) / name / "config.json").read_text())
        if meta["source_sha256"] != src or meta["batch"] != name:
            raise ValueError("Local comparison sources differ")
        table = unique(map(json.loads, data.splitlines()), ("task", "cell", "mode"))
        verify(table, expected, src, local=True)
        if reference is None:
            reference = table
            if any(frozen[name][k]["run"] != r["run"] or score(frozen[name][k]) != score(r)
                   for k, r in table.items()):
                raise ValueError("Local control differs from committed export")
        elif any(r["frame_assets_sha256"] != reference[k]["frame_assets_sha256"]
                 for k, r in table.items()):
            raise ValueError("Frame simulation models differ")
        excluded = [dict(task=r["task"], cell=r["cell"], mode=r["mode"],
                         peak_N=round(r["peak_N"], 6), reused=bool(r.get("reused_from")))
                    for key, r in sorted(table.items()) if r["passed"] and r["stage"] == "load"]
        report["local_only"][name] = dict(jsonl_sha256=sha256(data).hexdigest(),
                                          counts_vs_fxsight07=compare(table, reference),
                                          load_exclusions=excluded)
    return report


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--runs", type=Path, help="Optional read-only path to original local observation logs")
    args = ap.parse_args()
    print(json.dumps(audit(args.runs), sort_keys=True, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
