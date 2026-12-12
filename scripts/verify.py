"""Audit published records and links without requiring local media."""
import argparse
import csv
import json
import re
from pathlib import Path
import subprocess
from collections import Counter
import xml.etree.ElementTree as ET

from robot.ledger import ROOT, hash_file, records
from robot.run import expand


def verify(media=False):
    root = ROOT/"evidence"
    all_rows = {}
    total = 0
    for path in sorted((root/"configs").glob("*.json")):
        obj = json.loads(path.read_text())
        # Schema 1 sorted JSON keys. The tracked scene preserves grid nesting order.
        inputs = json.loads((ROOT/"scenes"/path.name).read_text())
        assert inputs == obj["settings"], path
        if obj["schema"] >= 2:
            assert obj["grid_order"] == list(inputs.get("grid", {})), path
        cases = expand(inputs)
        sha = hash_file(path)
        rows = list(records(root, obj["batch"]))
        finished = Counter()
        for r in rows:
            assert r["id"] not in all_rows, r["id"]
            all_rows[r["id"]] = r
            assert r["config_sha256"] == sha
            assert r["code_sha256"] == obj["code_sha256"]
            assert r["revision"] == obj["revision"]
            assert r["initial"] == cases[r["case"]], r["id"]
            assert r["replay"] == "python -m robot.run replay "+r["id"]
            assert r["outcome"] in {"fail","pass","aborted","interrupted","excluded"}
            if r["outcome"] != "interrupted":
                finished[r["case"]] += 1
            if r["outcome"] in {"pass","fail"}:
                assert len(r["assets_sha256"]) == 64
                assert r["metrics"]
                assert (r["outcome"]=="pass") == (len(r["events"])==0), r["id"]
        assert finished == Counter(range(len(cases))), path
        total += len(rows)
        print(path.stem, len(rows), dict(Counter(r["outcome"] for r in rows)))
    assert len(all_rows) == sum(1 for _ in records())
    for revision in {r["revision"] for r in all_rows.values()}:
        subprocess.run(["git", "cat-file", "-e", revision+"^{commit}"], check=True)
    if (root/"floor.csv").exists():
        with (root/"floor.csv").open() as f:
            cells = list(csv.DictReader(f))
        assert {r["id"] for r in cells} == {k for k,r in all_rows.items() if r["batch"] in ("vacuum","linked")}
        assert len(cells) == 84
        for cell in cells:
            r = all_rows[cell["id"]]
            assert cell["outcome"] == r["outcome"]
            assert float(cell["slip_mm"]) == r["metrics"]["slip_mm"]
    for fig in (root/"figures").glob("*.svg"):
        ET.parse(fig)
    if (root/"clips.json").exists():
        manifests = json.loads((root/"clips.json").read_text())
        for item in manifests["clips"]:
            r = all_rows[item["id"]]
            assert item["outcome"] == r["outcome"]
            if "matched" in item:
                paired = all_rows[item["matched"]]
                assert all(r["metrics"][k]==v for k,v in paired["metrics"].items())
                assert paired["outcome"]==r["outcome"] and paired["events"]==r["events"]
            if media:
                assert hash_file(ROOT/item["trace"]) == item["trace_sha256"]
        if media:
            for item in [*manifests["clips"],manifests["reel"]]:
                assert hash_file(ROOT/item["file"]) == item["sha256"]
    docs = [*ROOT.glob("*.md")]
    for folder in ("paper","design","video","evidence"):
        docs += list((ROOT/folder).rglob("*.md"))
    for path in docs:
        for link in re.findall(r'\]\(([^\s)]+)\)', path.read_text()):
            local = link.split("#")[0]
            if "://" not in local and local:
                assert (path.parent/local).exists(), (path.name, local)
    print(f"Verified {total} records and {len(docs)} documents")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--media",action="store_true")
    verify(parser.parse_args().media)
