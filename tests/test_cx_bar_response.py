import unittest
from unittest.mock import patch

import numpy as np

from cx import bar_response as panel
from cx import lag_panel as baseline


class BarResponse(unittest.TestCase):
    def setUp(self):
        self.phase = np.array(["start", "close", "raise", "raise", "open", "open"])
        self.now = np.array([0, 1, 2, 3, 4, 5])
        self.late = np.array([6, 7, 8, 4, 9])
        self.decision = np.column_stack([np.zeros((5,2)), [1, 0, 2, 4, 3]])
        self.scores = dict(response=dict(native=[1,2], host=[2], gpu=[2], device=[2]),
                           violations=[1,4],
                           candidate=dict(kept=2, referred=3, positive=1, positive_retained=1,
                                          missed=[], higher_coverage=True))

    def evaluate(self):
        return panel.route(self.phase, self.now, self.late, self.decision, self.scores)

    def test_ids_deduplicated_only_after_referral(self):
        result = self.evaluate()
        self.assertEqual(result["review_worlds"], [1,4,5,6,9])
        self.assertTrue(result["screening_only"])
        self.assertNotIn("start", result["phases"])
        self.assertEqual(result["phases"]["raise"]["retained"], 2)
        self.assertEqual(result["phases"]["raise"]["positive_retained"], 1)
        self.assertEqual(result["phases"]["open"]["disputes"], 1)

    def test_held_positive_and_dispute(self):
        self.scores["response"]["host"] = [1]
        self.scores["candidate"].update(positive=0, positive_retained=0)
        self.assertFalse(self.evaluate()["screening_only"])
        self.scores["violations"].append(3)
        self.scores["candidate"]["missed"] = [3]
        self.assertEqual(self.evaluate()["phases"]["raise"]["missed"], 1)
        self.assertFalse(self.evaluate()["screening_only"])

    def test_fails_closed(self):
        self.decision[2,2] = 1
        with self.assertRaises((ValueError, RuntimeError)):
            self.evaluate()
        self.decision[2,2] = 2.2
        with self.assertRaises((ValueError, RuntimeError)):
            self.evaluate()

    def test_preserve_original_experiment(self):
        original = baseline.collect, baseline.OUT, baseline.score
        with patch.object(panel, "inputs", return_value=(("model",), self.phase)):
            with panel.bar():
                self.assertEqual(baseline.OUT, panel.OUT)
                self.assertEqual(baseline.collect("bar"), ("model",))
                with self.assertRaises((ValueError, RuntimeError)):
                    baseline.collect("bar")
        self.assertEqual((baseline.collect, baseline.OUT, baseline.score), original)
