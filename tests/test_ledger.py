from pathlib import Path
import tempfile
import unittest

from robot.ledger import attempt, context, pack, records


class LedgerTest(unittest.TestCase):
    def test_log(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            common = context("example", {"a": 1}, root)
            with self.assertRaises(ValueError):
                context("example", {"a": 2}, root)
            case = dict(design="unit-test", mode="M", seed=42)
            with self.assertRaises(KeyboardInterrupt), attempt(root, common, 1, case) as first:
                raise KeyboardInterrupt
            with attempt(root, common, 1, case, first["id"]) as row:
                row.update(outcome="fail", metrics={"slip_mm": 100}, events=["slip"])
            with attempt(root, common, 2, case) as row:
                row["outcome"] = "excluded"
            self.assertEqual(len(pack(root, "example")), 3)
            self.assertEqual(len(pack(root, "example")), 3)
            rows = list(records(root))
            self.assertEqual(set(r["outcome"] for r in rows), {"fail", "interrupted", "excluded"})
            self.assertEqual(len(set(r["id"] for r in rows)), 3)
