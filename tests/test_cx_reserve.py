"""Exercise registration using synthetic keys only."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from cxbench.reserve import LABEL, commitment, reserve


class Reservations(unittest.TestCase):
    def test_one_time(self):
        key = b"-"*32
        with TemporaryDirectory() as folder, patch("cxbench.reserve.secrets.token_bytes", return_value=key):
            root = Path(folder).resolve()
            receipt = reserve(root)
            files = root/LABEL
            self.assertEqual(receipt, json.loads((files/"commitment.json").read_bytes()))
            self.assertNotIn(key.hex(), str(receipt))
            self.assertEqual(receipt["commitment"], commitment(key))
            self.assertEqual((files/"key.bin").stat().st_mode & 0o077, 0)
            with self.assertRaises(FileExistsError):
                reserve(root)
            self.assertEqual((files/"key.bin").read_bytes(), key)

    def test_bounds_and_redirection(self):
        for value in (b"a", "a"*32, bytes(33)):
            with self.assertRaises(ValueError):
                commitment(value)
        with TemporaryDirectory() as folder:
            root = Path(folder)
            alias = root/"alias"
            alias.symlink_to(root, target_is_directory=True)
            with self.assertRaises(ValueError):
                reserve(alias)
            self.assertFalse((root/LABEL).exists())
