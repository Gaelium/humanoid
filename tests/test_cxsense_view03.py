"""Rebuild matched optical summaries from the compact public development tables."""
from collections import defaultdict
import csv
from hashlib import sha256
import json
from pathlib import Path
from unittest import TestCase

from cxsense import pairs

FOLDER = Path(__file__).resolve().parents[1]/"cxsense"


def records(filename):
    with (FOLDER/filename).open(newline="") as stream:
        return list(csv.DictReader(stream))


def score(row):
    return dict(accepted=int(row["accepted"]), target=int(row["target"]), scene=int(row["scene"]),
                refusal=row["refusal"] or None, seconds=float(row["seconds"]))


def rebuild(items):
    groups = defaultdict(dict)
    for r in items:
        key = (r["task"], r["cell"], r["profile"])
        if r["method"] in groups[key]:
            raise ValueError("Repeated optical control")
        groups[key][r["method"]] = score(r)
    expected = {(c["task"], c["cell"], p) for c, p in pairs.jobs().values()}
    if set(groups) != expected:
        raise ValueError("Missing or extra optical group")
    rows = defaultdict(list)
    for (task, cell, profile), reports in groups.items():
        if set(reports) != set(rows[profile][0]["reports"] if rows[profile] else reports):
            raise ValueError("Unequal method denominator")
        rows[profile].append(dict(task=task, cell=cell, profile=profile, reports=reports))
    return {p: pairs.summarize(group) for p, group in rows.items()}


class PublicScreen(TestCase):
    def test_both_camera_counts_and_all_motion_decisions(self):
        summary = json.loads((FOLDER/"cxview03.json").read_text())
        self.assertEqual(sha256((FOLDER/"cxview01.csv").read_bytes()).hexdigest(), summary["history_sha256"])
        archive = records("cxview01.csv")
        current = records("cxview03.csv")
        self.assertEqual((len(archive), len(current)), (2460, 3740))
        full = rebuild(archive+current)
        self.assertEqual(full, summary["results"])
        self.assertEqual(pairs.decisions(full), summary["gates"])
        self.assertTrue(summary["gates"]["consider_static_action"])
        self.assertFalse(summary["gates"]["stationarity"])
        self.assertEqual(summary["gates"]["failed_profiles"], {"T": ["reverse"], "TV": ["reverse"]})
        with self.assertRaises(ValueError):
            rebuild(archive+current+[archive[0]])
        with self.assertRaises(ValueError):
            rebuild(archive+current[:-1])
