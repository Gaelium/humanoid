"""Read-only pairing of cxview02 with the matching historical observations."""
import argparse
import json
from pathlib import Path

from . import actions, audit, study
from .stats import paired


def observations(directory, name):
    if name not in ("fxsight07", "fxsight08"):
        raise ValueError("Unexpected archival control")
    path = Path(directory)/name/"runs.jsonl"
    if (path.is_symlink() or path.parent.is_symlink() or not path.is_file()
            or path.stat().st_size > 32_000_000):
        raise ValueError("Expected a regular, compact observation log")
    record = json.loads((study.ROOT/"cxsense"/"audit.json").read_text())
    expected = record["local_only"][name]["jsonl_sha256"]
    data = path.read_bytes()
    if study.digest(data) != expected:
        raise ValueError("Control differs from audited log")
    rows = list(map(json.loads, data.splitlines()))
    if any(r["batch"] != name or audit.score(r) != r["credited"] for r in rows):
        raise ValueError("Corrupt observation log")
    return audit.unique(rows, ("task", "cell", "mode")), expected


def compare(rows, archive):
    """Pair estimates and execution digests as well as scored outcomes."""
    summary = {}
    for mode in ("A", "S"):
        ref = {(r["task"], r["cell"]): archive[r["task"], r["cell"], mode] for r in rows}
        controls = {(r["task"], r["cell"]): r["methods"][mode] for r in rows}
        own = {(r["task"], r["cell"]): r["methods"]["H"] for r in rows}
        for key in ref:
            old = ref[key]
            for k in ("seed", "room", "image_sha256", "initial_sha256", "frame_assets_sha256"):
                if any(old[k] != method[key][k] for method in (controls, own)):
                    raise ValueError("The original input state or observation differs")
        executed = [k for k, r in ref.items() if r["executed"] and controls[k]["executed"]]
        paths = sum(ref[k]["path_sha256"] == controls[k]["path_sha256"] for k in executed)
        states = sum(ref[k]["metrics"]["final_sha256"] == controls[k]["metrics"]["final_sha256"]
                     for k in executed)
        def credit(index):
            return {k: audit.score(v) for k, v in index.items()}
        summary[mode] = dict(matched_inputs=len(ref), shared_executions=len(executed),
                             identical_estimates=sum(ref[k].get("estimate") == controls[k].get("estimate")
                                                     for k in ref),
                             identical_events=sum(ref[k]["events"] == controls[k]["events"] for k in ref),
                             identical_paths=paths, identical_final_states=states,
                             frozen_vs_old=paired(credit(controls), credit(ref)),
                             H_vs_old=paired(credit(own), credit(ref)))
    return summary


def checkpoint_pairs(rows):
    old = audit.checkpoint()
    out = {}
    for mode in ("A", "S"):
        before = {k: old[k+(mode,)]["credited"] for k in actions.PANEL}
        for method in (mode, "H"):
            after = {(r["task"], r["cell"]): r["methods"][method]["credited"] for r in rows}
            out[f"{mode}->{method}"] = paired(after, before)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--runs", type=Path, required=True, help="Read-only audit source")
    args = ap.parse_args()
    manifest, log_hash, rows = actions.read()
    out = dict(pilot=manifest["commit"], pilot_sha256=log_hash,
               checkpoint=checkpoint_pairs(rows), local_only={})
    for name in ("fxsight07", "fxsight08"):
        old, digest = observations(args.runs, name)
        out["local_only"][name] = dict(jsonl_sha256=digest, modes=compare(rows, old))
    print(json.dumps(out, sort_keys=True, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
