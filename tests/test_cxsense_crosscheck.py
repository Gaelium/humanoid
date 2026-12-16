"""Archived observations, outcomes and trajectory identity are distinct checks."""
import unittest
from cxsense import crosscheck


class CrossTests(unittest.TestCase):
    def setUp(self):
        ref = dict(seed=611, task="cup", cell="fixture", room="opaque", image_sha256="pixels",
                   initial_sha256="stow", frame_assets_sha256="model", executed=1, passed=1,
                   credited=1, screen_mm=8., path_sha256="reference", estimate={"x": .80},
                   events=[], metrics={"final_sha256": "original"})
        methods = {m: dict(ref, mode=m) for m in "ASH"}
        self.rows = [dict(task="cup", cell="fixture", methods=methods)]
        self.old = {("cup", "fixture", m): dict(ref, mode=m) for m in "AS"}

    def test_path_digest_is_not_terminal_state_identity(self):
        self.rows[0]["methods"]["A"]["metrics"] = {"final_sha256": "other"}
        result = crosscheck.compare(self.rows, self.old)
        self.assertEqual(result["A"]["identical_paths"], 1)
        self.assertEqual(result["A"]["identical_final_states"], 0)
        self.assertEqual(result["S"]["identical_final_states"], 1)

    def test_images_must_match(self):
        self.rows[0]["methods"]["H"]["image_sha256"] = "changed"
        with self.assertRaises(ValueError):
            crosscheck.compare(self.rows, self.old)

    def test_only_audited_files(self):
        with self.assertRaises(ValueError):
            crosscheck.observations(".", "other")
