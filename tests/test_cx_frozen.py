"""The frozen package can be verified without executing any external code."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from cx.frozen import MODULES, digest, verify


class FrozenTests(unittest.TestCase):
    def test_exact_inventory(self):
        source = {"__init__.py": b"example", "sensor.py": b""}
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            for name, blob in source.items():
                (root/name).write_bytes(blob)
            verify(root, source)
            (root/"sensor.py").write_bytes(b"change")
            with self.assertRaises(ValueError):
                verify(root, source)
            (root/"sensor.py").write_bytes(b"")
            (root/"extra").mkdir()
            with self.assertRaises(ValueError):
                verify(root, source)

    def test_selection(self):
        self.assertEqual(len(MODULES), len(set(MODULES)))
        self.assertTrue({"g7", "hardware", "skills"}.issubset(MODULES))
        self.assertFalse(set(MODULES) & {"cohort", "safe", "holdout", "tests"})
        a, b = {"a.py": b"a"}, {"b.py": b"b"}
        self.assertEqual(digest(a|b), digest(b|a))
        self.assertNotEqual(digest(a), digest(b))
