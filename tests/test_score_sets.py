"""The frozen development set, and the lock on the final one. The final set is never read here."""
from collections import Counter
import json
import unittest
from unittest.mock import patch

from score import run, sets


class Development(unittest.TestCase):
    def test_contents(self):
        cases = sets.read(sets.DEV)["cases"]
        self.assertEqual(len(cases), 150)
        self.assertEqual(set(Counter(c["task"] for c in cases).values()), {10})
        self.assertEqual(Counter(c["cell"] for c in cases), dict(same=38, item=37, room=38, both=37))
        for t in {c["task"] for c in cases}:
            self.assertEqual(Counter(c["cell"] in sets.FAMILIAR for c in cases if c["task"] == t), {True: 5, False: 5})
        seeds = [c["seed"] for c in cases]
        self.assertEqual(len(set(seeds)), 150)
        self.assertTrue(all(61_000_000 <= s < 61_001_000 for s in seeds))
        first = cases[:30]                              # the regression: every task once in each kind of room
        self.assertEqual(set(Counter((c["task"], c["cell"] in sets.FAMILIAR) for c in first).values()), {1})

    def test_rooms_and_options(self):
        from robot import home_holdout
        for i, c in enumerate(sets.read(sets.DEV)["cases"]):
            self.assertEqual(c["room"]["item"], c["task"])
            self.assertGreaterEqual(min(home_holdout.structural_margins(c["room"])), 0.)
            self.assertEqual(bool(c["options"].get("load_audit")), c["task"] in ("plate", "bowl", "spoon"))
            self.assertEqual(sets.request(sets.DEV, i)["room"], c["room"])

    def test_a_changed_file_is_refused(self):
        with patch.dict(sets._cache, clear=True), patch.object(sets.hashlib, "sha256") as h:
            h.return_value.hexdigest.return_value = "0" * 64
            with self.assertRaises(ValueError):
                sets.read(sets.DEV)

    def test_never_written_twice(self):
        with self.assertRaises(FileExistsError):
            sets.store(sets.SCENES / f"{sets.DEV}.json", sets.DEV, "x", [])


class Final(unittest.TestCase):
    def test_refused_without_a_claim(self):
        for claim in (None, "", "yes", True):
            with self.assertRaises(PermissionError):
                run.one(dict(set=sets.FINAL, index=0, controller="known", conditions=["none"], claim=claim))

    def test_only_the_hash_is_in_the_repository(self):
        self.assertFalse((sets.SCENES / f"{sets.FINAL}.json").exists())
        z = json.loads(sets.INDEX.read_text())[sets.FINAL]
        self.assertEqual((len(z["sha256"]), z["cases"]), (64, 1500))


if __name__ == "__main__":
    unittest.main()
