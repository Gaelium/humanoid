"""The verdict check of another simulator: job list, a cut-short run on MuJoCo 4.1.0, and the way simq compare reads it."""
import contextlib
import csv
import io
import json
from pathlib import Path
import tempfile
import unittest

from rig import check, versus
from simq import compare, gpu

JOB = dict(task="mug", cell="same", block="homesone", index=4, conditions=["base"])


class Jobs(unittest.TestCase):
    def test_one_job_per_request(self):
        jobs = versus.rows(["base", "firstbuild", "mid", "pos10"])
        self.assertEqual((len(jobs), sum(len(j["conditions"]) for j in jobs)), (30, 120))
        self.assertIn(dict(JOB, conditions=["base", "firstbuild", "mid", "pos10"]), jobs)

    def test_end_state_rule_gives_the_column_of_the_error_test(self):
        with open(check.CSV) as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(sum(int(r["end_state_right"]) == (not versus.WRONG_END & set(compare.events(r).split())) for r in rows), len(rows))

    def test_compare_reads_a_record_and_counts_a_miss(self):
        rows = [dict({k: JOB[k] for k in ("task", "cell", "block", "index")}, condition=c, strict_pass=s, events=[], end_mm=2., final_sha256="x")
                for c, s in (("base", 1), ("mid", 0))]
        with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()) as said:
            path = Path(tmp) / "other.jsonl"
            path.write_text(json.dumps(dict(status="done", record=dict(runs=rows))) + "\n")
            self.assertFalse(compare.compare(str(check.CSV), str(path)))
        self.assertIn("DIFFERS homesone 4 mug same mid | pass none | fail none", said.getvalue())
        self.assertIn("same verdict 1 of 2 (50.0%, need 98%)", said.getvalue())


@unittest.skipUnless(Path(gpu.python()).exists(), "no interpreter with MuJoCo 4.1.0")
class Other(unittest.TestCase):
    def test_a_short_run_on_the_cpu_path(self):
        run, = versus.cpu(dict(JOB, ticks=40))["runs"]
        self.assertEqual((run["mujoco"], run["stepper"], run["steps"], run["cut_short"]), ("4.1.0", "c", 800, True))
        self.assertNotIn("strict_pass", run)


if __name__ == "__main__":
    unittest.main()
