"""Publish per-tape interval bounds from an existing local cxloom01 report."""
import csv
import json
from pathlib import Path
import sys

from . import harness_fit as fit


def public_rows(report):
    if (report["batch"], report["plate_rows"], report["view_rows"], report["code"]) != (
            "cxloom01", fit.ROWS, fit.VIEW, fit.digest(Path(fit.__file__).read_bytes())):
        raise ValueError("Recompute with the matching code and source manifests")
    # Keep all method labels, explicitly link aliases and count each distinct
    # qpos × model only once. Both routing orientations are screened.
    rows = {}
    for key, result in report["records"].items():
        base = dict(row=result["row"], same_as="", tape_sha256=result["tape"],
                    trajectory_sha256=key, xml_sha256=result["xml"],
                    credited=result["credited"], frames=result["frames"], geoms=result["geoms"],
                    max_padding_mm=result["max_padding_mm"])
        for tag, design in (("i", "inner_fixed"), ("o", "outer_fixed")):
            spans = result[design]
            for feature, bound in spans.items():
                base[f"{tag}_{feature}_mm"] = bound["min_mm"]
            for status in ("coarse_unresolved", "unresolved"):
                base[f"{tag}_{status}"] = sum(b[status] for b in spans.values())
        rows[base["row"]] = base
    if len(rows) != report["unique"] or sum(r["frames"]-1 for r in rows.values()) != report["total_intervals"]:
        raise ValueError("Bad unique path count")
    for name, alias in report["aliases"].items():
        source = rows[alias["same_as"]]
        rows[name] = dict(source, row=name, same_as=source["row"], tape_sha256=alias["tape"])
    if len(rows) != report["executions"]:
        raise ValueError("Bad alias count")
    return list(rows.values())


if __name__ == "__main__":
    result = public_rows(json.loads(Path(sys.argv[1]).read_text()))
    writer = csv.DictWriter(sys.stdout, fieldnames=list(result[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(result)
