"""Study 16: its arms are candidate 7 with switches of plan7.json and nothing else, and the arithmetic of the fresh trial. No stored result is read, so this runs anywhere."""
import json
import unittest

import numpy as np

from plant import trial7
from study16 import arms, design


class Arms(unittest.TestCase):
    def test_base_is_candidate7(self):
        self.assertEqual(arms.arm("c7"), trial7.arm(trial7.kept()))

    def test_steps_word_for_word(self):
        for name in arms.FIVE:
            self.assertEqual(arms.arm(name), trial7.arm([*trial7.kept(), name]), name)

    def test_level_is_nothing_but_level(self):
        """Of press2 only the lag that tells level hands that a bowl stands, and their slower way down."""
        a, b = arms.arm("five"), arms.arm("five+level")
        gentle, pace = b["options"].pop("gentle"), b["planner"].pop("pace")
        self.assertEqual((gentle, pace), (dict(level=.016), {"bowl level": dict(Lower=1, Land=.6)}))
        a["options"].pop("gentle", None), a["planner"].pop("pace", None)
        self.assertEqual(json.dumps(a, sort_keys=True), json.dumps(b, sort_keys=True))

    def test_lean_has_no_over(self):
        self.assertNotIn("over", arms.arm("lean+level")["options"]["feel"])
        self.assertTrue(arms.arm("lean+level")["options"]["feel"]["far"])


class Design(unittest.TestCase):
    def test_bar(self):
        """One request, four conditions, (ok, hard) of base and arm."""
        x = np.zeros((1, 1, 4, 4), dtype=bool)
        x[0, 0, 1, 2] = True                                        # one run won at mid, no press
        self.assertTrue(design.bar(x)["all"][0])
        x[0, 0, 1, 3] = True                                        # the same run presses
        self.assertFalse(design.bar(x)["all"][0])
        x[0, 0, 1, 3], x[0, 0, 0, 0] = False, True                  # lost at none
        self.assertFalse(design.bar(x)["all"][0])

    def test_power(self):
        self.assertAlmostEqual(design.power(.03, .007, 600), .82, delta=.02)       # the brief's figure
        self.assertLess(design.power(.01, .01, 600), .05)


if __name__ == "__main__":
    unittest.main()
