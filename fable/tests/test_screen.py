"""Summary of plan-only screens against an executed reference batch."""
import json
import tempfile
import unittest
from pathlib import Path

from fable import screen


class Summary(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        root = Path(self.tmp.name)
        self.old = screen.EVIDENCE, screen.RUNS
        screen.EVIDENCE, screen.RUNS = root / "evidence", root / "runs"
        screen.EVIDENCE.mkdir()
        (screen.RUNS / "fxs").mkdir(parents=True)
        rows = ["task,cell,seed,mode,credited", "cup,room,1,M,1", "cup,room,2,M,0", "cup,both,3,M,1",
                "cup,room,1,E,0", "mug,room,4,M,0"]
        (screen.EVIDENCE / "fxref.csv").write_text("\n".join(rows) + "\n")
        blocked = {"deepest": "carry", "witnesses": {"carry": {"('a', 'b')": 3, "('c', 'd')": 1}}}
        runs = [dict(task="cup", cell="room", seed=1, planned=1, events=["planned"]),
                dict(task="cup", cell="room", seed=2, planned=1, events=["planned"]),
                dict(task="cup", cell="both", seed=3, events=["refused"], search=blocked),
                dict(task="mug", cell="room", seed=4, events=["refused"], search=blocked)]
        (screen.RUNS / "fxs" / "runs.jsonl").write_text("".join(json.dumps(r) + "\n" for r in runs))
        (screen.RUNS / "fxs" / "config.json").write_text(json.dumps(
            dict(args=dict(options='{"variant": "x", "plan_only": true}'), source_sha256="ab" * 32)))

    def tearDown(self):
        screen.EVIDENCE, screen.RUNS = self.old
        self.tmp.cleanup()

    def test_counts_gains_and_losses_by_request(self):
        z = screen.summarise("fxref", ["fxs"])
        s = z["screens"]["fxs"]
        self.assertEqual(s["tasks"]["cup"], dict(n=3, reference=2, planned=2, gain=1, loss=1))
        self.assertEqual(s["tasks"]["mug"], dict(n=1, reference=0, planned=0, gain=0, loss=0))
        self.assertEqual(s["tasks"]["all"], dict(n=4, reference=2, planned=2, gain=1, loss=1))
        self.assertEqual(s["lost"], [["cup", "both", 3, "carry", "('a', 'b')"]])
        self.assertEqual(s["options"]["variant"], "x")
        self.assertEqual(s["errors"], 0)

    def test_mode_selects_the_reference_rows(self):
        z = screen.summarise("fxref", ["fxs"], mode="M")
        self.assertEqual(z["mode"], "M")
        self.assertEqual(z["screens"]["fxs"]["requests"], 4)

    def test_markdown_has_one_row_per_task_and_a_total(self):
        text = screen.markdown(screen.summarise("fxref", ["fxs"]))
        self.assertIn("| cup | 3 | 2 | 2 (+1, -1) |", text)
        self.assertIn("| **all** | 4 | 2 | 2 (+1, -1) |", text)


if __name__ == "__main__":
    unittest.main()
