"""Aggregate complete cxcloth03 groups, keeping failures in every denominator."""
import argparse
import json
from pathlib import Path

import numpy as np

from .audit import digest, drape_stats, summary, wilson
from .material import samples
from .study import MODELS, PHASES, schedule, write


def quality(rows):
    n = len(rows)
    valid = sum(row["qualified"] for row in rows)
    k = sum(row["within"] for row in rows)
    if valid != n:
        return {"n": n, "qualified": valid, "within_0.05": k, "wilson95": wilson(k, n),
                "rank_correlation": None, "mean_error": None, "mae": None, "passes": False}
    stats = drape_stats([r["measured"] for r in rows], [r["predicted"] for r in rows])
    if not np.isfinite(stats["rank_correlation"]):
        stats["rank_correlation"] = None
        stats["passes"] = False
    stats["qualified"] = valid
    return stats


def paired(before, after):
    if [r["fabric"] for r in before] != [r["fabric"] for r in after]:
        raise ValueError("Mismatched fabrics")
    n = len(before)
    draw = np.random.default_rng(314159).integers(n, size=(32768, n))

    def interval(d):
        return np.quantile(np.mean(d[draw], axis=1), [.025, .975]).tolist()

    change = np.array([int(b["within"])-int(a["within"]) for a, b in zip(before, after)])
    data = dict(n=n, gains=int((change > 0).sum()), losses=int((change < 0).sum()),
                net_fraction=float(change.mean()), paired_interval95=interval(change))
    if all(a["qualified"] for a in before+after):
        mae = np.array([abs(a["error"])-abs(b["error"]) for a, b in zip(before, after)])
        data.update(mae_reduction=float(mae.mean()), mae_reduction_interval95=interval(mae))
    return data


def compare(folder):
    groups, digests, reference = {}, {}, None
    for phase in PHASES:
        path = folder/f"cxcloth03_{phase}.json"
        if not path.exists() and phase in ("boundary", "refine"):
            continue
        info = json.loads(path.read_text())
        digests[phase] = digest(path)
        identity = (info["registered"], info["protocol_sha256"], info["fabrics_sha256"])
        if reference is not None and reference != identity:
            raise ValueError("Mismatched registered inputs")
        reference = identity
        expected = schedule(phase)
        if (info["batch"] != "cxcloth03" or info["phase"] != phase
                or [r["id"] for r in info["rows"]] != [c.key for c in expected]):
            raise ValueError(f"Incomplete or mismatched {phase} schedule")
        groups[phase] = info["rows"]
    frozen = {r["fabric"]: r["predicted"] for r in
              summary()["B_cusick_drape"]["models"]["ortho_5mm"]["rows"]}
    rows = groups["pilot"] + groups["primary"]
    baseline = {m: sorted((r for r in rows if r["model"] == m), key=lambda r: r["fabric"])
                for m in MODELS}
    for group in baseline.values():
        if [r["fabric"] for r in group] != [f.code for f in samples()]:
            raise ValueError("Missing or repeated fabrics")
    scores = {m: quality(group) for m, group in baseline.items()}
    pairs = {f"{a}_to_{b}": paired(baseline[a], baseline[b])
             for a, b in (("original", "corrected"), ("corrected", "tensor"),
                          ("tensor", "kes"), ("original", "kes"))}
    sensitivity = {}
    for phase in ("boundary", "refine"):
        if phase not in groups:
            continue
        for row in groups[phase]:
            base = next(r for r in baseline[row["model"]] if r["fabric"] == row["fabric"])
            delta = None
            if row["qualified"] and base["qualified"]:
                delta = row["predicted"]-base["predicted"]
            sensitivity[row["id"]] = delta
    original_vs_archive = {r["fabric"]: r["predicted"]-frozen[r["fabric"]]
                           if r["qualified"] else None for r in baseline["original"]}
    return dict(input_sha256=digests, primary=scores, contrasts=pairs,
                original_minus_archived_Kd=original_vs_archive, mesh_minus_primary_Kd=sensitivity)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--folder", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    data = compare(args.folder)
    write(args.out, data)


if __name__ == "__main__":
    main()
